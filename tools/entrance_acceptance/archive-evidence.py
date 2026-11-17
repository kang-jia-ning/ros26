#!/usr/bin/env python3
"""Archive raw evidence, verify every file hash, then remove archived copies."""
import hashlib
import json
import os
from pathlib import Path
import tarfile
import time
ROOT=Path('/home/ucar/gazebo_evidence')
SUB=ROOT/'parking-resume-20261116'
ARCHIVE=ROOT/'raw-evidence-through-v17-20261117.tar.gz'
MANIFEST=SUB/'ARCHIVE_MANIFEST.json'
FINAL={'layout1-v16.bO44yG','random1-v16.OmRJOO','random2-v16.iT0MOM','random3-v16.Q5NfUd',
       'random2b.wwnakL','random2-v17-r1.bKFK0D','random2-v17-r2.NPGc7G'}
SUMMARY={'REPORT.md','acceptance.json','acceptance.csv','historical-attempt-index.json',
         'validation-state.json','hash-verification.json','integrity.json','CLOSEOUT.json',
         'ARCHIVE_MANIFEST.json'}
def keep(p):
    if p in (ARCHIVE,MANIFEST) or p.name.endswith('.tar.gz.tmp'):return True
    parts=p.relative_to(ROOT).parts
    if p.name=='initial-layout.json':return True
    if p.parent==SUB and p.name in SUMMARY:return True
    if len(parts)>2 and parts[0]==SUB.name and parts[1] in FINAL:
        if p.name=='result.json':return True
        if p.name in {'failure-incident.json','entrance-evidence.json','implementation.sha256',
                      'protected-files.sha256','protected-pre-check.txt','protected-post-check.txt',
                      'protected-pre.sha256','protected-post.sha256'}:return True
    return False
def digest(f):
    h=hashlib.sha256()
    while True:
        b=f.read(4*1024*1024)
        if not b:break
        h.update(b)
    return h.hexdigest()
assert not ARCHIVE.exists(), 'Archive already exists: do not overwrite'
paths=sorted(p for p in ROOT.rglob('*') if (p.is_file() or p.is_symlink()) and not keep(p))
records=[]
with tarfile.open(str(ARCHIVE)+'.tmp','w:gz',compresslevel=1,dereference=False) as tar:
    for i,p in enumerate(paths):
        rel=str(p.relative_to(ROOT));stat=p.lstat()
        if p.is_symlink():rec={'path':rel,'type':'symlink','target':os.readlink(p)}
        else:
            with p.open('rb') as f:sha=digest(f)
            rec={'path':rel,'type':'file','size':stat.st_size,'sha256':sha}
        tar.add(str(p),arcname=rel,recursive=False)
        after=p.lstat()
        assert (stat.st_size,stat.st_mtime_ns)==(after.st_size,after.st_mtime_ns), f'File changed: {p}'
        records.append(rec)
        if i%1000==0:print(f'archived {i}/{len(paths)}',flush=True)
print('archive closed; verifying all members',flush=True)
lookup={r['path']:r for r in records};seen=set()
with tarfile.open(str(ARCHIVE)+'.tmp','r:gz') as tar:
    for member in tar:
        rec=lookup[member.name]
        if rec['type']=='file':
            f=tar.extractfile(member);assert f is not None
            assert digest(f)==rec['sha256'], f'Archive hash mismatch: {member.name}'
        else:assert member.issym() and member.linkname==rec['target']
        seen.add(member.name)
assert seen==set(lookup)
Path(str(ARCHIVE)+'.tmp').replace(ARCHIVE)
with ARCHIVE.open('rb') as f:archive_sha=digest(f)
doc={'archive':str(ARCHIVE),'archive_sha256':archive_sha,'archive_size_bytes':ARCHIVE.stat().st_size,
     'verified_all_members':True,'member_count':len(records),'uncompressed_file_bytes':sum(r.get('size',0) for r in records),
     'records':records,'retained_results':'4 v16 layouts + baseline replay + 2 v17 attempts; new layouts not generated',
     'originals_removed_after_hash_verification':False}
MANIFEST.write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
# Recheck the originals immediately before removing their duplicate copies.
for rec,p in zip(records,paths):
    if rec['type']=='file':
        with p.open('rb') as f:assert digest(f)==rec['sha256'], f'Original changed: {p}'
    else:assert os.readlink(p)==rec['target']
for p in paths:p.unlink()
for p in sorted(ROOT.rglob('*'),key=lambda p:len(p.parts),reverse=True):
    if p.is_dir() and not p.is_symlink():
        try:p.rmdir()
        except OSError:pass
doc['originals_removed_after_hash_verification']=True
MANIFEST.write_text(json.dumps(doc,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in doc.items() if k!='records'},ensure_ascii=False,indent=2),flush=True)
