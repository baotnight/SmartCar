"""Practice only: compatible with the official 4-byte-length TCP protocol."""
import argparse,json,random,socket,struct
from pathlib import Path
import cv2,numpy as np
ROOT=Path(__file__).resolve().parent
def main(args):
    manifest=json.loads((ROOT/'artifacts/split_manifest.json').read_text(encoding='utf-8'))
    choices=random.Random(args.seed).sample(manifest['images'],2)
    packets=[]
    for i,record in enumerate(choices,1):
        image=cv2.imdecode(np.fromfile(str(ROOT/record['path']),np.uint8),cv2.IMREAD_COLOR)
        image=cv2.resize(image,(64,64),interpolation=cv2.INTER_LANCZOS4)
        ok,data=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,95]);assert ok
        packets.append(data.tobytes())
        print(f"图片{i}: {manifest['labels'][record['label']]} / {record['path']}")
    if args.dry_run:return
    if not args.server:raise SystemExit('--server is required')
    input('仅限赛前练习；比赛由裁判发图。按回车发送这2张图片，Ctrl+C取消：')
    with socket.create_connection((args.server,args.port),timeout=10) as connection:
        for data in packets:connection.sendall(struct.pack('>I',len(data))+data)
    print('发送完成：接收端应生成model_image_1.jpg和model_image_2.jpg')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--server');p.add_argument('--port',type=int,default=8206)
    p.add_argument('--seed',type=int);p.add_argument('--dry-run',action='store_true');main(p.parse_args())
