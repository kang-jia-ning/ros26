#!/usr/bin/env python3
"""Send recognized or typed questions to the Gazebo collaboration node."""

import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatusArray
from gazebo_msgs.msg import ModelStates
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String

# Catkin’s devel executable is a relay with a different sys.path[0].
sys.path.insert(0, str(Path(__file__).resolve().parent))
from asr import AsrError, build_backend
from asr.xfyun_tts import XfyunSpeech
from voice_rules import load_rules, normalize, parse


ITEMS = {'Food': '食品', 'Electronics': '电子产品', 'Daily_Necessities': '日用品'}


class Speech:
    def __init__(self, engine, voice, xfyun_config, xfyun_voice):
        if engine not in ('tts_local', 'tts_xfyun'):
            raise ValueError('未知播报引擎 {}'.format(engine))
        self.online = XfyunSpeech(xfyun_config, xfyun_voice) if engine == 'tts_xfyun' else None
        self.binary = shutil.which('espeak-ng')
        if not self.binary:
            rospy.logwarn('缺少本地播报引擎 espeak-ng')
        self.voice = voice
        self.messages = queue.Queue()
        self.lock = threading.Lock()
        self.pending = 0
        self.generation = 0
        self.closed = False
        threading.Thread(target=self._run, name='tts', daemon=True).start()

    def say(self, utterance):
        with self.lock:
            if self.closed:
                return
            self.pending += 1
            self.generation += 1
            self.messages.put(utterance)

    def snapshot(self):
        with self.lock:
            return self.pending, self.generation

    def _run(self):
        for utterance in iter(self.messages.get, None):
            rospy.loginfo('播报 %s', utterance)
            try:
                if self.online:
                    try:
                        self.online.play(utterance)
                    except (AsrError, OSError, subprocess.SubprocessError) as exc:
                        rospy.logwarn('讯飞在线播报失败，尝试本地播报 %s', exc)
                    else:
                        rospy.loginfo('讯飞在线播报播放完成 %s', utterance)
                        continue
                if self.binary:
                    subprocess.run([self.binary, '-v', self.voice, '-s', '150', '--', utterance],
                                   check=True, timeout=20)
                    rospy.loginfo('本地播报播放完成 %s', utterance)
            except (OSError, subprocess.SubprocessError) as exc:
                rospy.logwarn('本地播报失败 %s', exc)
            finally:
                with self.lock:
                    self.pending -= 1

    def close(self):
        with self.lock:
            self.closed = True
            self.messages.put(None)


def wait_for_sim():
    """Wait for live Gazebo and navigation data before accepting orders."""
    expected_models = {'car3', 'cube_0', 'cube_1', 'cube_2'}
    expected_joints = {'r_joint'} | {'arm_joint{}'.format(i) for i in range(1, 6)}
    settled = set()
    inputs = (
        ('/gazebo/model_states', ModelStates, lambda m: expected_models.issubset(m.name)),
        ('/joint_states', JointState, lambda m: expected_joints.issubset(m.name)),
        ('/clock', Clock, lambda m: not m.clock.is_zero()),
        ('/scan', LaserScan, lambda m: bool(m.ranges)),
        ('/move_base/status', GoalStatusArray, lambda m: True),
    )

    def mark(message, condition):
        topic, accept = condition
        if accept(message):
            settled.add(topic)

    subscribers = [rospy.Subscriber(topic, kind, mark, callback_args=(topic, accept), queue_size=1)
                   for topic, kind, accept in inputs]
    frames = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(frames)
    deadline = time.monotonic() + 150
    missing = {topic for topic, _, _ in inputs}
    try:
        rospy.loginfo('等待 Gazebo、控制器和导航就绪')
        while time.monotonic() < deadline and not rospy.is_shutdown():
            ready = not missing.difference(settled)
            if ready and frames.can_transform('map', 'base_link', rospy.Time(0)):
                return True
            time.sleep(0.25)
        if not rospy.is_shutdown():
            pending = sorted(missing.difference(settled))
            if not frames.can_transform('map', 'base_link', rospy.Time(0)):
                pending.append('map → base_link TF')
            rospy.logerr('仿真就绪超时，缺少 %s', ', '.join(pending))
        return False
    finally:
        listener.unregister()
        for subscriber in subscribers:
            subscriber.unregister()


class VoiceDispatch:
    def __init__(self):
        self.rules = load_rules(rospy.get_param('~rules_file'))
        self.speech = Speech(rospy.get_param('~speech_engine', 'tts_local'),
                             rospy.get_param('~speech_voice', 'cmn'),
                             rospy.get_param('~xfyun_config', '~/.config/voice/xfyun.yaml'),
                             rospy.get_param('~xfyun_voice', 'xiaoyan'))
        self.lock = threading.Lock()
        self.shutdown = threading.Event()
        self.backend = None
        self.active = None
        self.confirming = None
        self.grasp_reported = False
        self.announce = None
        self.announce_expected = None
        self.ready = rospy.Publisher('/sim_collab/ready', String, queue_size=5)
        self.subscribers = [
            rospy.Subscriber('/question', String, self.on_question, queue_size=10),
            rospy.Subscriber('/sim_collab/status', String, self.on_status, queue_size=10),
            rospy.Subscriber('/sim_collab/done', String, self.on_done, queue_size=10),
            rospy.Subscriber('/sim_collab/announce', String, self.on_announce, queue_size=10),
        ]
        rospy.on_shutdown(self.close)
        if rospy.get_param('~asr_enabled', True):
            question = rospy.Publisher('/question', String, queue_size=5)
            threading.Thread(target=self.recognize, args=(question,), name='asr', daemon=True).start()

    def recognize(self, question):
        backend = None
        try:
            name = rospy.get_param('~asr_backend', 'vosk')
            backend = build_backend(name, rospy.get_param('~model_dir', '~/voice/vosk-model'),
                                    rospy.get_param('~mic_device', 'default'),
                                    rospy.get_param('~xfyun_config', '~/.config/voice/xfyun.yaml'))
            backend.start()
            with self.lock:
                if self.shutdown.is_set():
                    return
                self.backend = backend
            rospy.loginfo('识别后端 %s 已启动，可以说「小车，把食品送到仓库」', name)
            while not self.shutdown.is_set():
                pending, generation = self.speech.snapshot()
                if pending:
                    self.shutdown.wait(0.1)
                    continue
                try:
                    sentence = backend.listen_once(timeout=5)
                except Exception as exc:
                    rospy.logwarn_throttle(10, '识别失败 %s', exc)
                    self.shutdown.wait(1)
                    continue
                pending, after = self.speech.snapshot()
                if sentence:
                    rospy.loginfo('识别原文 %r', sentence)
                    # The microphone can also hear prompts emitted by this node.
                    if not pending and generation == after:
                        question.publish(String(data=sentence))
                    else:
                        rospy.loginfo('忽略与本地播报重叠的识别结果')
        except Exception as exc:
            rospy.logwarn('识别后端未启动 %s。文本入口 /question 可用', exc)
        finally:
            if backend is not None:
                backend.stop()

    def _dispatch(self, item):
        if not self.ready.get_num_connections():
            rospy.logwarn('/sim_collab/ready 暂无订阅者')
            self.speech.say('仿真尚未就绪')
            return
        self.active = item
        self.grasp_reported = False
        self.announce = None
        self.ready.publish(String(data=item))
        rospy.loginfo('派单 %s', item)
        self.speech.say('收到，正在前往取货')

    def on_question(self, message):
        text = message.data
        sentence = normalize(text)
        rospy.loginfo('/question 原文 %r', text)
        if not sentence:
            return
        with self.lock:
            if self.active:
                self.speech.say('上一单还在执行')
                return
            if self.confirming and sentence in ('确认', '取消'):
                item, self.confirming = self.confirming, None
                if sentence == '确认':
                    self._dispatch(item)
                else:
                    self.speech.say('已取消')
                return
            self.confirming = None
            item = parse(text, self.rules)['item']
            if item not in ITEMS:
                self.speech.say('没听清要送什么')
            elif self.rules.get('confirm_required', False):
                self.confirming = item
                self.speech.say('请确认送{}'.format(ITEMS[item]))
            else:
                self._dispatch(item)

    def on_status(self, message):
        with self.lock:
            if self.active and not self.grasp_reported and message.data == 'grasp state: GRASPING':
                self.grasp_reported = True
                self.speech.say('已抓取，正在运送')

    def on_done(self, message):
        fields = message.data.split('|')
        if len(fields) < 2 or fields[0] not in ('OK', 'FAIL'):
            return
        with self.lock:
            if self.active != fields[1]:
                return
            item, self.active = self.active, None
            rospy.loginfo('/sim_collab/done 原文 %r', message.data)
            if fields[0] == 'FAIL':
                self.speech.say('任务失败，请检查')
            elif self.announce:
                self.speech.say(self.announce)
            else:
                self.announce_expected = item
            self.announce = None

    def on_announce(self, message):
        text = message.data
        with self.lock:
            if self.announce_expected and self.announce_expected in text:
                self.announce_expected = None
                self.speech.say(text)
            elif self.active and self.active in text:
                self.announce = text

    def close(self):
        self.shutdown.set()
        with self.lock:
            backend = self.backend
        if backend is not None:
            backend.stop()
        self.speech.close()


def main():
    rospy.init_node('voice_dispatch')
    if rospy.get_param('~wait_for_sim', False) and not wait_for_sim():
        return
    VoiceDispatch()
    rospy.loginfo('仿真就绪，语音任务入口已接通')
    rospy.spin()


if __name__ == '__main__':
    main()
