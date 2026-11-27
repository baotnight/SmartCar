# 二轮三大类模型训练与部署

类别顺序固定，不能按文件夹拼音或字典序重新排序：

| 模型输出 | 大类 | 数据集原目录 | 对应响声次数 |
|---:|---|---|---:|
| 0 | 武器 | 武器/枪支、爆炸物 | 1 |
| 1 | 物资 | 物资/急救包、望远镜 | 2 |
| 2 | 交通工具 | 载具/装甲车、救护车 | 3 |

此处响声次数只是与车端事件的映射，当前视觉/控制改动不包含蜂鸣器硬件驱动。

## 已生成的文件

`artifacts/model.ncnn.param`与`artifacts/model.ncnn.bin`为FP32部署文件，已复制到兄弟目录`校内赛图像控制代码-new`根目录。还保留`best_model.pt`、TorchScript、ONNX、类别文件、固定数据划分、训练日志和验证报告。

板卡启动必须同时有`.param`和`.bin`两文件。新车端默认从可执行文件目录加载，也可用`CAR_ASSET_DIR`指定模型与接收图片的共同目录。`fopen model.ncnn.param failed`表示文件位置/读取问题，不表示需要重新训练模型。

采用预训练MobileNetV3-Small的特征部分，加全局池化与三分类头。模型约3.69MB权重。推理契约是固定64×64、BGR读取后转RGB、OpenCV INTER_LANCZOS4缩放；归一化为：

```text
mean = [123.675, 116.28, 103.53]
norm = [1/(255*0.229), 1/(255*0.224), 1/(255*0.225)]
input = in0
output = out0，三个原始logits，不在模型末尾重复Softmax
```

车端`LQ_NCNN::Infer(image, confidence)`完成相同处理，并计算Softmax置信度。不要混用默认96×96的旧训练脚本或旧MNIST模型。

## 训练与评估

官方304张图片按六个小类分层，先对原图固定划分，再只对训练集增强。训练244张，验证30张，测试30张。按文件SHA256去重，固定种子42。模型选择仅用验证集，最后评估测试集。

已训练35轮：验证29/30（96.67%），测试28/30（93.33%）。两张测试错误均来自武器类，详见混淆矩阵和逐图结果。测试数量较小，这些是给定数据来源的离线结果，不是对未知赛场图片的保证。模型没有将验证/测试图再次用于训练。

`verification.json`使用真实NCNN运行时、ONNX Runtime与PyTorch评估全部304张图，三者类别输出一致，最大logit差异约0.000211。报告里的速度是Windows主机测量，不是龙芯板速度。

## 复现

使用独立Python环境，先按本机CUDA情况安装PyTorch/torchvision，再安装其余依赖。不要为训练强制卸载现有GPU版PyTorch。

```powershell
python -m pip install -r requirements.txt
powershell -ExecutionPolicy Bypass -File .\run_all.ps1 -Epochs 35
```

脚本依次准备数据、训练、导出NCNN、复制模型到车端源码目录、运行转换一致性验证。默认从二轮官方资料目录读取数据集zip。首次训练会从PyTorch官方地址下载约10MB预训练权重；本机已缓存。NCNN验证运行时安装在本目录`tools/ncnn_runtime`，不覆盖系统包。

也可分别运行：

```text
python prepare_data.py
python train.py --epochs 35
python export_model.py --install
python verify_model.py
```

`tools/pnnx.exe`来自已有训练资料；导出脚本明确指定FP32、固定输入形状并检查`in0/out0`。NCNN模型只是数据文件，仍须在板卡配套NCNN库上验证加载和耗时。

## 图片接收与赛前练习

`official`保留官方接收程序和教程。将`tcp_image_server`上传到板卡，在与project相同的工作目录运行。它使用TCP 8206，接收后生成`model_image_receive/model_image_1.jpg`、`model_image_2.jpg`。比赛由裁判发送图片，不能用自有脚本发图干预比赛。

以下仅用于赛前练习，脚本会显示真实类别，并在回车确认后发送两张64×64 JPEG；协议与官方发送端一致：

```text
python send_images.py --dry-run --seed 42
python send_images.py --server 板卡实际IP --port 8206
```

车端第1、2个圆环分别使用第1、2张图片。网页只显示板卡推理结果，电脑不参与比赛中的推理。目录变更或每轮重新接收后，检查两张文件确实来自本轮。

参考：[Torchvision模型定义](https://docs.pytorch.org/vision/stable/models/generated/torchvision.models.mobilenet_v3_small.html)、[PNNX转换工具](https://github.com/pnnx/pnnx)。本项目使用自定义64×64微调预处理，未直接采用预训练模型默认224×224裁剪。
