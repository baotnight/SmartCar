param([int]$Epochs=35, [switch]$SkipVerify)
$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
function Run-Python([string[]]$PythonArgs) {
    & python @PythonArgs
    if($LASTEXITCODE -ne 0) {throw "Python step failed: $PythonArgs"}
}
Run-Python -PythonArgs @('prepare_data.py')
Run-Python -PythonArgs @('train.py','--epochs',"$Epochs")
Run-Python -PythonArgs @('export_model.py','--install')
if(-not $SkipVerify) {
    if(-not (Test-Path -LiteralPath 'tools/ncnn_runtime/ncnn')) {
        Run-Python -PythonArgs @('-m','pip','install','--target','tools/ncnn_runtime','--no-deps','ncnn==1.0.20261020')
    }
    Run-Python -PythonArgs @('verify_model.py')
}
Write-Host '训练、导出完成。模型已复制到车端源码根目录；需重新编译并上传车端程序。'
