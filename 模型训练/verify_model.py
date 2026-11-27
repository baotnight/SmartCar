"""Compare the exported NCNN and ONNX models with PyTorch on every original."""
import hashlib,json,sys,time
import numpy as np
import onnxruntime as ort
import torch
from common import ROOT, LABELS, read_rgb, tensor, load_model
sys.path.insert(0,str(ROOT/"tools/ncnn_runtime"))
import ncnn

def main():
    torch.set_num_threads(2)
    manifest=json.loads((ROOT/"artifacts/split_manifest.json").read_text(encoding="utf-8"))
    net=load_model(ROOT/"artifacts/best_model.pt")
    session=ort.InferenceSession(str(ROOT/"artifacts/model.onnx"),providers=["CPUExecutionProvider"])
    native=ncnn.Net();native.opt.num_threads=1;native.opt.use_vulkan_compute=False
    native.opt.use_fp16_storage=False;native.opt.use_fp16_arithmetic=False
    assert native.load_param(str(ROOT/"artifacts/model.ncnn.param"))==0
    assert native.load_model(str(ROOT/"artifacts/model.ncnn.bin"))==0
    max_ncnn=max_onnx=0.;reports=[];timings=[];confusions={s:np.zeros((3,3),dtype=int) for s in ["train","val","test"]}
    for entry in manifest["images"]:
        rgb=read_rgb(ROOT/entry["path"]);x=tensor(rgb).unsqueeze(0)
        with torch.no_grad(): reference=net(x).numpy().reshape(-1)
        output=session.run(["out0"],{"in0":x.numpy()})[0].reshape(-1)
        mat=ncnn.Mat.from_pixels(rgb,ncnn.Mat.PixelType.PIXEL_RGB,64,64)
        mat.substract_mean_normalize([123.675,116.28,103.53],[1/(255*.229),1/(255*.224),1/(255*.225)])
        start=time.perf_counter()
        with native.create_extractor() as extractor:
            assert extractor.input("in0",mat)==0
            code,value=extractor.extract("out0");assert code==0
            prediction=np.array(value).reshape(-1).copy()
        timings.append((time.perf_counter()-start)*1000)
        max_ncnn=max(max_ncnn,float(np.max(np.abs(reference-prediction))))
        max_onnx=max(max_onnx,float(np.max(np.abs(reference-output))))
        expected=int(reference.argmax());actual=int(prediction.argmax())
        assert actual==expected==int(output.argmax()),entry["path"]
        confusions[entry["split"]][entry["label"],actual]+=1
        reports.append({"path":entry["path"],"split":entry["split"],"truth":entry["label"],"prediction":actual})
    assert max_ncnn<.002 and max_onnx<.002,(max_ncnn,max_onnx)
    report={"images":len(reports),"argmax_agreement":1.0,"max_abs_error_ncnn":max_ncnn,
            "max_abs_error_onnx":max_onnx,"host_ncnn_mean_ms":float(np.mean(timings)),
            "note":"Windows host measurement, not Loongson board latency",
            "splits":{k:{"count":int(v.sum()),"accuracy":float(v.trace()/v.sum()),"confusion":v.tolist()} for k,v in confusions.items()},
            "predictions":reports}
    (ROOT/"artifacts/verification.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k!="predictions"},ensure_ascii=False,indent=2))

if __name__=="__main__":main()
