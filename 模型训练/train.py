"""Train a compact pretrained MobileNetV3 feature encoder and 3-class head."""
import argparse, json, random, time
import numpy as np
import torch
from torch import nn
from torch.utils.data import Dataset, DataLoader
from torchvision.transforms import v2
from common import ROOT, LABELS, MEAN, NORM, Classifier, read_rgb, tensor, load_model

class Images(Dataset):
    def __init__(self, records):
        self.items=[(read_rgb(ROOT/r["path"]),r["label"]) for r in records]
    def __len__(self): return len(self.items)
    def __getitem__(self,i):
        image,label=self.items[i]
        return torch.from_numpy(image.transpose(2,0,1).copy()),label

def evaluate(net, loader, device):
    net.eval();confusion=np.zeros((3,3),dtype=int);loss=0
    mean=torch.tensor(MEAN,device=device)[None,:,None,None];norm=torch.tensor(NORM,device=device)[None,:,None,None]
    with torch.no_grad():
        for images, labels in loader:
            labels=labels.to(device);logits=net((images.to(device).float()-mean)*norm)
            loss+=nn.functional.cross_entropy(logits,labels,reduction="sum").item()
            for a,b in zip(labels.cpu().tolist(),logits.argmax(1).cpu().tolist()):confusion[a,b]+=1
    n=int(confusion.sum())
    return {"count":n,"accuracy":float(confusion.trace()/max(1,n)),"loss":loss/max(1,n),"confusion":confusion.tolist()}

def main(args):
    random.seed(args.seed);np.random.seed(args.seed);torch.manual_seed(args.seed)
    torch.set_num_threads(4)
    device="cuda" if torch.cuda.is_available() and not args.cpu else "cpu"
    if device=="cuda":torch.cuda.manual_seed_all(args.seed)
    manifest=json.loads((ROOT/"artifacts/split_manifest.json").read_text(encoding="utf-8"))
    loaders={split:DataLoader(Images([r for r in manifest["images"] if r["split"]==split]),
            batch_size=args.batch_size,shuffle=split=="train",num_workers=0) for split in ["train","val","test"]}
    net=Classifier(pretrained=not args.from_scratch).to(device)
    optimizer=torch.optim.AdamW([{"params":net.features.parameters(),"lr":args.lr*.2},
                                {"params":net.head.parameters(),"lr":args.lr}],weight_decay=1e-4)
    schedule=torch.optim.lr_scheduler.CosineAnnealingLR(optimizer,args.epochs)
    aug=v2.Compose([v2.RandomHorizontalFlip(.5),v2.RandomAffine(8,translate=(.04,.04),scale=(.92,1.08)),
                    v2.ColorJitter(.12,.12,.10,.025)])
    mean=torch.tensor(MEAN,device=device)[None,:,None,None];norm=torch.tensor(NORM,device=device)[None,:,None,None]
    history=[];best=(-1,float("-inf"));start=time.time()
    print(f"device={device}, parameters={sum(p.numel() for p in net.parameters())}, epochs={args.epochs}",flush=True)
    for epoch in range(args.epochs):
        net.train();correct=total=0;total_loss=0
        for images,labels in loaders["train"]:
            images=aug(images.to(device)).float();labels=labels.to(device)
            optimizer.zero_grad(set_to_none=True);logits=net((images-mean)*norm)
            loss=nn.functional.cross_entropy(logits,labels,label_smoothing=.03)
            loss.backward();optimizer.step()
            total_loss+=loss.item()*len(labels);correct+=(logits.argmax(1)==labels).sum().item();total+=len(labels)
        val=evaluate(net,loaders["val"],device);schedule.step()
        row={"epoch":epoch+1,"train_loss":total_loss/total,"train_accuracy":correct/total,"val":val}
        history.append(row);print(json.dumps(row),flush=True)
        score=(val["accuracy"],-val["loss"])
        if score>best:
            best=score;torch.save({"model":net.cpu().state_dict(),"labels":LABELS,"epoch":epoch+1,
                "image_size":64,"pretrained":not args.from_scratch},ROOT/"artifacts/best_model.pt");net.to(device)
    net=load_model(ROOT/"artifacts/best_model.pt",device)
    metrics={"architecture":"MobileNetV3SmallFeatures+Linear3","labels":LABELS,"input_size":[1,3,64,64],
             "pretrained":not args.from_scratch,"split_counts":manifest["counts"],"seed":args.seed,
             "epochs":args.epochs,"seconds":time.time()-start,"validation":evaluate(net,loaders["val"],device),
             "test":evaluate(net,loaders["test"],device),"history":history,
             "evaluation_note":"Official-source stratified holdout; no claim of unseen race accuracy."}
    (ROOT/"artifacts/metrics.json").write_text(json.dumps(metrics,ensure_ascii=False,indent=2),encoding="utf-8")
    print("FINAL",json.dumps({k:v for k,v in metrics.items() if k!="history"},ensure_ascii=False),flush=True)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--epochs",type=int,default=35);p.add_argument("--batch-size",type=int,default=32)
    p.add_argument("--lr",type=float,default=.003);p.add_argument("--seed",type=int,default=42)
    p.add_argument("--cpu",action="store_true");p.add_argument("--from-scratch",action="store_true")
    main(p.parse_args())
