#!/usr/bin/env bash
set -e -o pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
categories=${CATEGORIES:-"Food Daily_Necessities Electronics"}
cd /home/ucar/gazebo_ws
t=/home/ucar/gazebo_evidence/electronics-tools
# rg ships outside the default PATH on this host; fall back to the bundled copy.
if ! command -v rg >/dev/null 2>&1; then
 for cand in /usr/local/lib/codex/codex-path/rg /usr/bin/rg; do
  if [[ -x "$cand" ]]; then PATH="$(dirname "$cand"):$PATH"; export PATH; break; fi
 done
fi
command -v rg >/dev/null 2>&1 || { echo "rg not found" >&2; exit 127; }
label=${1:?layout label required}
ros_port=${2:?ROS port required}
layout=${3:-random}
r=$(mktemp -d /home/ucar/gazebo_evidence/parking-resume-20261116/${label}.XXXXXX)
echo "$r" >"/home/ucar/gazebo_evidence/parking-resume-20261116/${label}.path"
prev=/home/ucar/gazebo_evidence/ppocr-electronics-retest.cJw0jV
cp "$prev/protected-files.sha256" "$r/protected-files.sha256"
# Preserve the established baseline, then extend protection to every voice
# implementation and the actual navigation image used by this workspace.
python3 - "$r/protected-files.sha256" <<'PY'
import hashlib,sys
from pathlib import Path
p=Path(sys.argv[1]); lines=p.read_text().splitlines()
known={line.split(maxsplit=1)[1].lstrip('*') for line in lines}
extra=sorted(Path('src').rglob('voice_*.py'))+[Path('src/sim_collab/maps/scene.pgm')]
for path in extra:
    name=str(path.resolve())
    if name not in known:
        lines.append(hashlib.sha256(path.read_bytes()).hexdigest()+'  '+name)
p.write_text('\n'.join(lines)+'\n')
PY
finish_hashes() {
 local rc=$?
 trap - EXIT
 python3 "$script_dir/finalize-run.py" "$r" >"$r/process-finalize.log" 2>&1 || rc=91
 sha256sum -c "$r/protected-files.sha256" >"$r/protected-post-check.txt" 2>&1 || rc=90
 awk '{print $2}' "$r/protected-files.sha256" | xargs sha256sum >"$r/protected-post.sha256"
 printf '%s\n' "$rc" >"$r/run-exit-code.txt"
 exit "$rc"
}
trap finish_hashes EXIT
sha256sum -c "$r/protected-files.sha256" >"$r/protected-pre-check.txt"
awk '{print $2}' "$r/protected-files.sha256" | xargs sha256sum >"$r/protected-pre.sha256"
cp "$prev/capture.py" "$r/"
sha256sum src/sim_collab/scripts/nav_scan.py src/sim_collab/src/collab_local_planner.cpp src/sim_collab/src/sim_collab_node.cpp src/sim_collab/launch/nav_scene.launch > "$r/implementation.sha256"
python3 - "$r/model-category-evidence.json" <<'PY'
import hashlib,json,sys
from pathlib import Path
records=[]
for i,category in enumerate(('Food','Daily_Necessities','Electronics')):
    p=Path('src/car3/models/cube')/('model_'+str(i)+'.sdf')
    text=p.read_text()
    obj=p.parent/'meshes'/('cube_'+str(i)+'.obj')
    mtl=obj.with_suffix('.mtl')
    material=mtl.read_text()
    texture=next(line.split(maxsplit=1)[1] for line in material.splitlines() if line.startswith('map_Kd '))
    assert obj.name in text and mtl.name in obj.read_text() and texture==category+'.png'
    records.append({'model':'cube_'+str(i),'category':category,'sdf':str(p.resolve()),
                    'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'sdf_text':text,
                    'obj':str(obj.resolve()),'material':str(mtl.resolve()),'material_text':material,
                    'texture':str((mtl.parent/texture).resolve())})
Path(sys.argv[1]).write_text(json.dumps(records,ensure_ascii=False,indent=2)+'\n')
PY
for cat in $categories; do
 mkdir "$r/$cat"
 case "$cat" in
 Food) word=食品; model=cube_0; dx='p.x - 1.0, p.y + 2.98'; wav=/home/ucar/gazebo_evidence/ppocr-food.S6g0SX/food.wav;;
 Daily_Necessities) word=日用品; model=cube_1; dx='p.x - 1.0, p.y + 1.5'; wav=$(find /home/ucar/gazebo_evidence/ppocr-daily.E4MyjP -maxdepth 1 -name '*.wav' -print -quit);;
 Electronics) word=电子产品; model=cube_2; dx='p.x - 2.55, p.y + 2.22'; wav="$t/electronics.wav";;
 esac
 # 与 src/sim_collab/scripts/warehouse_ocr.py 的 CATEGORY_WORDS 保持一致。
 # 节点会把标牌文字归一化后认成同义词中的任意一个（例：Electronics 读成“电子”）。
 ocr_word=$word
 case "$cat" in
  Food) ocr_re="'食品', '食物'";;
  Daily_Necessities) ocr_re="'日用品', '日用', '生活用品'";;
  Electronics) ocr_re="'电子', '电器'";;
 esac
 ocr_expr="any(w in s for w in ($ocr_re))"
 cp "$wav" "$r/$cat/command.wav"
 ln -s ../contacts.log "$r/$cat/contacts.log"
 sed -e "s/Electronics/$cat/g" -e "s/电子产品/$word/g" -e "s|__OCR_WORD__|$ocr_expr|" -e "s/cube_2/$model/g" -e "s/p.x - 2.55, p.y + 2.22/$dx/" "$script_dir/audit.py" >"$r/$cat/audit.py"
 sed -e 's/electronics.wav/command.wav/' -e 's/lock = probe_dir/lock = Path(__file__).parent/' -e "s/Electronics/$cat/g" "$t/replay_once.py" >"$r/$cat/replay.py"
done
"$t/start-private-audio.sh" "$r"
mkdir "$r/ros"
source "$r/audio.env"
export DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority ROS_MASTER_URI=http://127.0.0.1:${ros_port} GAZEBO_MASTER_URI=http://127.0.0.1:$((ros_port+1)) ROS_LOG_DIR="$r/ros" PYTHONDONTWRITEBYTECODE=1
source /opt/ros/noetic/setup.bash
source devel/setup.bash
# Keep gzserver and its ROS helpers on cores 0-7 and leave 8-11 for the
# audit observers, so a busy audit stream cannot slow the clock down.
setsid taskset -c 0-7 roslaunch sim_collab voice_debug.launch gui:=false rviz:=false asr_backend:=vosk mic_device:=pulse:voice_input.monitor </dev/null >"$r/launch.log" 2>&1 &
echo "$!" >"$r/launch.pid"
for i in {1..60}; do
 if rg -q '锥桶: 10/10' "$r/launch.log" && rg -q 'Pickup vision ready: backend=ocr' "$r"/ros/latest/rosout.log 2>/dev/null; then break; fi
 sleep 1
done
if [[ "$layout" == one ]]; then
 python3 /home/ucar/gazebo_evidence/parking-resume-20261116/parking-layout-one.py --run-dir "$r" | tee "$r/layout-fixture.log"
elif [[ "$layout" == recorded:* ]]; then
 python3 /home/ucar/gazebo_evidence/parking-resume-20261116/parking-layout-one.py --run-dir "$r" --layout-json "${layout#recorded:}" | tee "$r/layout-fixture.log"
fi
if [[ -n "${INITIAL_ROBOT_POSE:-}" ]]; then
 python3 "$script_dir/initial-robot-pose.py" "$r" "$INITIAL_ROBOT_POSE"
fi
python3 /home/ucar/gazebo_evidence/parking-resume-20261116/record-layout.py "$r"
setsid python3 -u /home/ucar/gazebo_evidence/parking-resume-20261116/parking-capture.py --dir "$r/parking-capture" --seconds 3600 </dev/null >"$r/parking-capture.log" 2>&1 &
echo "$!" >"$r/parking-capture.pid"
# The Gazebo transport client spins 17 threads at ~33% each, i.e. ~380% CPU
# for a stream that only needs counting. On this 12-core host that competes
# with gzserver (another ~260%) and drags the simulation to 0.13x real time,
# which invalidates every wall-clock budget in the node. Bound the whole
# observer to one core; its output and the audit evidence are unchanged.
taskset -c 8 setsid "$t/contacts" </dev/null >"$r/contacts.log" 2>&1 &
echo "$!" >"$r/contacts.pid"
setsid python3 -u "$r/capture.py" "$r" </dev/null >"$r/capture.log" 2>&1 &
echo "$!" >"$r/capture.pid"
setsid python3 -u /home/ucar/gazebo_evidence/parking-resume-20261116/scan-audit.py "$r" </dev/null >"$r/scan-audit.log" 2>&1 &
echo "$!" >"$r/scan-audit.pid"
setsid python3 -u "$script_dir/velocity-probe.py" "$r" </dev/null >"$r/velocity-probe.log" 2>&1 &
echo "$!" >"$r/velocity-probe.pid"
for i in {1..20}; do
 if rg -q '^coverage' "$r/contacts.log" && rg -q 'vosk 已启动' "$r"/ros/latest/voice_dispatch-*.log; then break; fi
 sleep 1
done
rg -q '^coverage' "$r/contacts.log"
rg -q 'Pickup vision ready: backend=ocr' "$r"/ros/latest/rosout.log
for cat in $categories; do
 task="$r/$cat"
 python3 -u "$task/audit.py" "$task" >"$task/audit.log" 2>&1 &
 audit=$!
 echo "$audit" >"$task/audit.pid"
 for i in {1..18}; do
  if [[ -f "$task/armed" ]]; then break; fi
  sleep 1
 done
 test -f "$task/armed"
 python3 "$task/replay.py" | tee "$task/replay.log"
 wait "$audit"
 python3 "$script_dir/timing.py" "$task" >"$task/timing.log"
 python3 - "$task/result.json" "$cat" <<'PY'
import sys,json
j=json.load(open(sys.argv[1])); cat=sys.argv[2]
assert j['ready']==[cat] and j['end'], (j['ready'],j['end'])
print(cat,j['done'], j['task_sim_s'],j['task_wall_s'],flush=True)
assert j['done']==['OK|'+cat+'|'+{'Food':'食品区','Daily_Necessities':'日用品区','Electronics':'电子产品区'}[cat]], j['done']
assert j['announce']==['仿真任务已完成，已将'+cat+'放入'+{'Food':'食品区','Daily_Necessities':'日用品区','Electronics':'电子产品区'}[cat]], j['announce']
assert j['contact_coverage']['covers_task'] and not j['contact_coverage']['robot_wall_or_cone_contacts'], j['contact_coverage']
assert j['settled']['verified'] and j['settled']['samples'][-1]['distance']<=.25, j['settled']
assert j['ocr']['t']<(j['warehouse_nav'] or j['release'])['t']
PY
done

sha256sum -c "$r/protected-files.sha256"
printf "Requested voice orders passed: %s\n" "$r"
