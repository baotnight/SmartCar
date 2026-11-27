"""Export FP32 NCNN with in0/out0, plus ONNX for independent parity checks."""
import argparse, hashlib, json, shutil, subprocess
from pathlib import Path
import torch
from common import ROOT, LABELS, load_model

def main(args):
    torch.set_num_threads(2)
    net=load_model(ROOT/"artifacts/best_model.pt");sample=torch.zeros(1,3,64,64)
    traced=torch.jit.trace(net,sample);traced.save(str(ROOT/"artifacts/model.pt"))
    torch.onnx.export(net,sample,str(ROOT/"artifacts/model.onnx"),input_names=["in0"],
                      output_names=["out0"],opset_version=13,dynamo=False)
    tool=Path(args.pnnx).resolve()
    subprocess.run([str(tool),"model.pt","inputshape=[1,3,64,64]","fp16=0"],cwd=ROOT/"artifacts",check=True)
    lines=(ROOT/"artifacts/model.ncnn.param").read_text().splitlines()
    if not any(" in0" in x and x.startswith("Input") for x in lines): raise RuntimeError("NCNN input must be in0")
    if "out0" not in lines[-1].split(): raise RuntimeError("NCNN output must be out0")
    deployment={"labels":LABELS,"image_size":[64,64],"color":"RGB","resize":"OpenCV INTER_LANCZOS4",
                "mean":[123.675,116.28,103.53],"norm":[1/(255*.229),1/(255*.224),1/(255*.225)],
                "input":"in0","output":"out0","output_kind":"logits","precision":"fp32","sha256":{}}
    target=ROOT.parent/"校内赛图像控制代码-new"
    for name in ["model.ncnn.param","model.ncnn.bin"]:
        src=ROOT/"artifacts"/name;deployment["sha256"][name]=hashlib.sha256(src.read_bytes()).hexdigest()
        if args.install:shutil.copy2(src,target/name)
    (ROOT/"artifacts/deployment.json").write_text(json.dumps(deployment,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps(deployment,ensure_ascii=False,indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--pnnx",default=str(ROOT/"tools/pnnx.exe"))
    p.add_argument("--install",action="store_true");main(p.parse_args())
