"""Compile the real camera-independent image.cpp and replay saved 160x97 frames.
Optional --baseline points to a saved, unmodified image.cpp for before/after review.
Colored overlays are inpainted approximately; raw grayscale frames are preferable.
"""
from pathlib import Path
import argparse
import json
import re
import shutil
import struct
import subprocess
import tempfile
import cv2
import numpy as np
from PIL import Image, ImageDraw

PROJECT = Path(__file__).resolve().parents[1]
WORKSPACE = PROJECT.parents[2]
COMPILER = shutil.which('g++')

def compile_source(source, target, harness, baseline=False):
    flags = [COMPILER, '-std=c++17', '-O2', '-Wall', '-Wextra',
             '-I', str(PROJECT/'app/inc'), '-I', str(PROJECT/'driver/inc')]
    if baseline:
        text = source.read_text(encoding='utf-8-sig')
        body = text[text.index('uint8_t g_VideoImageData'):text.index('void Image_DrawOverlay')]
        body = re.sub(r'^static cv::Mat.*\n', '', body, flags=re.M)
        body = re.sub(r'#if PARKING_ENABLE\n.*?#endif\n', '', body, flags=re.S)
        # 原版未提供无相机编译入口，只提取原函数；不重写其搜线/补线实现。
        body += '\nCrossingStatus Image_GetCrossingStatus(){return CrossingStatus{};}\n'
        body += '\nObstacleStatus Image_GetObstacleStatus(){return ObstacleStatus{};}\n'
        generated = target.with_suffix('.cpp')
        generated.write_text('#include "image.h"\n#include <cmath>\n#include <cstring>\n'
                             '#include <cstdlib>\n#include <iostream>\n'+body, encoding='utf-8')
        source = generated
    subprocess.run(flags + ['-DIMAGE_ALGORITHM_ONLY=1', '-DPARKING_ENABLE=0', '-DROUND2_MODEL_ENABLE=0', str(source),
                            str(PROJECT/'app/src/crossing.cpp'),str(PROJECT/'app/src/obstacle.cpp'),
                            str(harness), '-o', str(target)], check=True)

def load_frame(path, dilate, threshold_offset):
    color = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    if color is None or color.shape[:2] != (97,160):
        raise ValueError(f'expected 160x97 frame: {path}')
    gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)
    rgb = color.astype(np.int16)
    mask = ((rgb.max(axis=2)-rgb.min(axis=2)>45) & (rgb.max(axis=2)>90)).astype(np.uint8)*255
    if dilate:
        mask = cv2.dilate(mask, np.ones((3,3), np.uint8))
    gray = cv2.inpaint(gray, mask, 2, cv2.INPAINT_TELEA)
    threshold, _ = cv2.threshold(gray,0,255,cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    return path, color, gray, max(1,min(254,int(threshold)+threshold_offset))

def replay(executable, samples):
    packet = b''.join(struct.pack('<II',int(path.stem),threshold) +
                      np.ascontiguousarray(gray[::-1]).tobytes() for path,color,gray,threshold in samples)
    stdout = subprocess.run([str(executable)], input=packet, stdout=subprocess.PIPE, check=True).stdout.decode('utf-8',errors='replace')
    results = {}
    for line in stdout.splitlines():
        if line.startswith('FRAME '):
            values = list(map(int,line.split()[1:])); frame,center,count = values[:3]
            results[frame] = {'center':center, 'points':[values[3+i*4:7+i*4] for i in range(count)]}
        elif line.startswith('CROSS '):
            values = list(map(int,line.split()[1:])); results[values[0]]['cross'] = values[1:]
        elif line.startswith('OBS '):
            values = list(map(int,line.split()[1:])); results[values[0]]['obstacle'] = values[1:]
    for path,color,gray,threshold in samples:
        result = results[int(path.stem)]
        result['black_mid_control_rows'] = [r for r,l,rr,m in result['points'] if r<=40 and gray[96-r,m]<=threshold]
        result['spatial_jumps'] = [r for i,(r,l,rr,m) in enumerate(result['points'])
                                   if i and r<=60 and abs(m-result['points'][i-1][3])>6]
    return results

def summarize(results):
    return {'frames':len(results),
            'black_mid_control_rows':sum(len(r['black_mid_control_rows']) for r in results.values()),
            'spatial_jumps_over_6px':sum(len(r['spatial_jumps']) for r in results.values()),
            'cross_candidates':[k for k,r in results.items() if r['cross'][0]],
            'cross_repaired_frames':[k for k,r in results.items() if r['cross'][2]>0],
            'obstacle_active_frames':[k for k,r in results.items() if r.get('obstacle',[0,0])[1]],
            'obstacle_blocked_frames':[k for k,r in results.items() if r.get('obstacle',[0,0,0])[2]]}

def render(gray, result):
    color = cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
    cross = result['cross']
    for row,left,right,mid in result['points']:
        for col,rgb in ((left,(0,0,255)),(right,(0,255,0)),(mid,(255,0,0))):
            cv2.circle(color,(col,96-row),1,rgb,-1)
        if cross[2] and cross[3]<=row<=cross[4]:
            cv2.circle(color,(mid,96-row),1,(255,0,255),-1)
    cv2.line(color,(0,56),(159,56),(0,180,180),1)
    return color

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images',type=Path,default=WORKSPACE/'copy/out/图传上位机-new/image')
    parser.add_argument('--output',type=Path,default=WORKSPACE/'tmp/crossing-replay')
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--dilate',type=int,choices=(0,1),default=0)
    parser.add_argument('--threshold-offset',type=int,default=0)
    args = parser.parse_args()
    if not COMPILER: raise SystemExit('g++ is required')
    paths = sorted((p for p in args.images.glob('*.jpg') if p.stem.isdigit()),key=lambda p:int(p.stem))
    if not paths: raise SystemExit('No numbered JPEG frames found')
    samples = [load_frame(p,args.dilate,args.threshold_offset) for p in paths]
    args.output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='car-crossing-') as directory:
        temp = Path(directory)
        compile_source(PROJECT/'app/src/image.cpp',temp/'unit.exe',PROJECT/'tests/crossing_test.cpp')
        subprocess.run([str(temp/'unit.exe')],check=True)
        compile_source(PROJECT/'app/src/image.cpp',temp/'after.exe',PROJECT/'tests/image_replay_harness.cpp')
        after = replay(temp/'after.exe',samples)
        before = None
        if args.baseline:
            compile_source(args.baseline,temp/'before.exe',PROJECT/'tests/image_replay_harness.cpp',True)
            before = replay(temp/'before.exe',samples)
    report = {'note':'Overlay removal is approximate; this is not an on-car validation.',
              'dilate':args.dilate,'threshold_offset':args.threshold_offset,'after':summarize(after)}
    if before: report['before'] = summarize(before)
    for name,results in [('after',after),('before',before)]:
        if results is not None: (args.output/f'{name}.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
    (args.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    selected = [23935,23936,23939,23944,23965,23967]
    chosen = [s for s in samples if int(s[0].stem) in selected]
    if not chosen: chosen = samples[::max(1,len(samples)//6)][:6]
    for page in range((len(chosen)+2)//3):
        group = chosen[page*3:page*3+3]
        columns = 3 if before else 2
        canvas = Image.new('RGB',(columns*320,len(group)*222),'#202020'); draw=ImageDraw.Draw(canvas)
        for row,(path,original,gray,threshold) in enumerate(group):
            frame=int(path.stem)
            pictures=[('ORIGINAL',original)]
            if before: pictures.append((f"BEFORE center={before[frame]['center']}",render(gray,before[frame])))
            pictures.append((f"AFTER center={after[frame]['center']}",render(gray,after[frame])))
            for column,(label,picture) in enumerate(pictures):
                canvas.paste(Image.fromarray(cv2.cvtColor(picture,cv2.COLOR_BGR2RGB)).resize((320,194)),(column*320,row*222+24))
                draw.text((column*320+4,row*222+5),f'{frame} {label}',fill='white')
        canvas.save(args.output/f'comparison-{page}.png')
    print(json.dumps(report,indent=2))
    print('Output:',args.output)
if __name__=='__main__': main()
