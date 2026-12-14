param([string]$Out = "demo.mvpack", [int]$N = 96)
& "$PSScriptRoot\..\build\Release\preprocess.exe" --nx $N --ny $N --nz $N `
    --cell 0.02 --field 1 --out $Out --verify
