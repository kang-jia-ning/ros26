# v17 evidence archive

证据根目录：`/home/ucar/gazebo_evidence`。

当前验收索引：`parking-resume-20261116/acceptance.json`，全部历史终态消息索引：`parking-resume-20261116/historical-attempt-index.json`。
原始数据归档：`raw-evidence-through-v17-20261117.tar.gz`。
逐文件SHA256与归档校验记录：`parking-resume-20261116/ARCHIVE_MANIFEST.json`。
没有用删除失败记录来缩小统计分母。新随机布局未执行，不能声称有6个最终布局。

归档将原审计工具、音频及逐秒地图等原始数据一起压缩。下次运行 `tools/entrance_acceptance/run-layout.sh` 之前，先恢复其依赖（不启动ROS，不改比赛文件）：

```bash
cd /home/ucar/gazebo_evidence
python3 - <<'PY'
import fnmatch
import tarfile
from pathlib import Path
root=Path('/home/ucar/gazebo_evidence')
patterns=[
 'electronics-tools/*',
 'ppocr-electronics-retest.cJw0jV/capture.py',
 'ppocr-electronics-retest.cJw0jV/protected-files.sha256',
 'ppocr-food.S6g0SX/*.wav',
 'ppocr-daily.E4MyjP/*.wav',
 'parking-resume-20261116/parking-layout-one.py',
 'parking-resume-20261116/record-layout.py',
 'parking-resume-20261116/parking-capture.py',
 'parking-resume-20261116/scan-audit.py',
 'parking-resume-20261116/cleanup-run.py',
]
with tarfile.open(root/'raw-evidence-through-v17-20261117.tar.gz','r:gz') as archive:
 for member in archive:
  if any(fnmatch.fnmatchcase(member.name, pattern) for pattern in patterns):
   assert (root/member.name).resolve().is_relative_to(root.resolve()) if hasattr(Path,'is_relative_to') else '..' not in Path(member.name).parts
   archive.extract(member,root)
PY
```

若需检查原始轨迹，可按ARCHIVE_MANIFEST中的相对路径用 `tar -xzf` 定点恢复；例如：

```bash
tar -xzf /home/ucar/gazebo_evidence/raw-evidence-through-v17-20261117.tar.gz \
 -C /home/ucar/gazebo_evidence \
 parking-resume-20261116/random2-v17-r2.NPGc7G/Food/trace.jsonl
```

当前失败即停状态：random2-v17-r2 Food的nav_pick失败。需用户确认后才能开展下一轮功能排查/修改；本轮没有自动续跑。
