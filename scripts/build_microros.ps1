param(
    [string]$Image = "microros/micro_ros_static_library_builder:jazzy"
)

$ErrorActionPreference = "Stop"
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$dependency = "GSRL/Dependence/micro_ros_stm32cubemx_utils/microros_static_library_ide"
$output = Join-Path $projectRoot "$dependency/libmicroros"

docker info *> $null
if ($LASTEXITCODE -ne 0) {
    throw "Docker Engine is not running. Start Docker Desktop and retry."
}

docker pull $Image
if ($LASTEXITCODE -ne 0) {
    throw "Failed to pull $Image"
}

docker run --rm `
    --volume "${projectRoot}:/project" `
    --env "MICROROS_LIBRARY_FOLDER=$dependency" `
    $Image
if ($LASTEXITCODE -ne 0) {
    throw "micro-ROS library generation failed"
}

$library = Join-Path $output "libmicroros.a"
$headers = Join-Path $output "include"
if (-not (Test-Path -LiteralPath $library) -or
    -not (Test-Path -LiteralPath $headers -PathType Container)) {
    throw "Builder completed without producing the expected library and headers."
}

Write-Host "Generated $library"
Write-Host "Generated $headers"
