"""Extract official archive safely and split ORIGINAL images before augmentation."""
import argparse
import hashlib
import json
import random
import zipfile
from collections import defaultdict, Counter
from pathlib import Path
from common import ROOT, LABELS, ALIASES, read_rgb

def prepare(archive, seed=42):
    records=[]; buckets=defaultdict(list); seen={}
    with zipfile.ZipFile(archive) as source:
        for entry in sorted(source.infolist(), key=lambda x:x.filename):
            parts=Path(entry.filename).parts
            if entry.is_dir() or Path(entry.filename).suffix.lower() not in {".jpg",".jpeg",".png"}: continue
            if len(parts)!=4 or parts[1] not in ALIASES: raise ValueError(entry.filename)
            category=ALIASES[parts[1]]; data=source.read(entry)
            digest=hashlib.sha256(data).hexdigest()
            if digest in seen:
                if seen[digest]!=category: raise ValueError("Conflicting duplicate labels")
                continue
            seen[digest]=category
            name=f"{parts[2]}_{parts[3]}"
            target=ROOT/"dataset"/LABELS[category]/name
            target.parent.mkdir(parents=True, exist_ok=True); target.write_bytes(data)
            read_rgb(target)  # fail on corrupt input
            record={"path":target.relative_to(ROOT).as_posix(),"label":category,
                    "subclass":parts[2],"sha256":digest,"source":entry.filename}
            buckets[parts[2]].append(record)
    rng=random.Random(seed)
    for subclass, items in sorted(buckets.items()):
        rng.shuffle(items); n=len(items); nv=max(1,round(n*.1)); nt=max(1,round(n*.1))
        for i,item in enumerate(items):
            item["split"]="val" if i<nv else "test" if i<nv+nt else "train"
            records.append(item)
    manifest={"labels":LABELS,"seed":seed,"archive_sha256":hashlib.sha256(Path(archive).read_bytes()).hexdigest(),
              "counts":dict(Counter(x["split"] for x in records)),"images":records}
    (ROOT/"artifacts").mkdir(exist_ok=True)
    (ROOT/"artifacts/split_manifest.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding="utf-8")
    (ROOT/"artifacts/labels.txt").write_text("\n".join(LABELS)+"\n",encoding="utf-8")
    print(json.dumps({"labels":LABELS,"counts":manifest["counts"],"subclasses":{k:len(v) for k,v in buckets.items()}},ensure_ascii=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--archive",type=Path,default=ROOT.parents[1]/"新增官方文件等/雁过观碑组图片数据集.zip")
    p.add_argument("--seed",type=int,default=42);a=p.parse_args();prepare(a.archive,a.seed)
