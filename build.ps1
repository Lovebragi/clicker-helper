# s3_clicker 一键编译 / 烧录
#
#   .\build.ps1                    # 编译
#   .\build.ps1 flash              # 烧到 COM8
#   .\build.ps1 monitor            # 看串口
#   .\build.ps1 build-flash        # 编译 + 烧录
#   .\build.ps1 -Port COM5 flash   # 指定串口
#
# 工具链：PlatformIO 的 xtensa-esp-elf（G:\tools\platformio\packages），
# 环境变量由 clicker_sensor\idf-env.ps1 统一设置（含 IDF_MAINTAINER=1）。

[CmdletBinding()]
param(
    [ValidateSet('build', 'flash', 'monitor', 'build-flash', 'fullclean')]
    [string]$Action = 'build',
    [string]$Port = 'COM8'
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
. (Join-Path $root 'idf-env.ps1')

Push-Location $PSScriptRoot
try {
    switch ($Action) {
        'build' { idf -B build build }
        'flash' { idf -B build -p $Port flash }
        'monitor' { idf -B build -p $Port monitor }
        'build-flash' {
            idf -B build build
            if ($LASTEXITCODE -eq 0) { idf -B build -p $Port flash }
        }
        'fullclean' {
            $b = Join-Path $PSScriptRoot 'build'
            if (Test-Path $b) { Remove-Item -Recurse -Force $b }
            Write-Host "已删除 $b"
        }
    }
} finally {
    Pop-Location
}
