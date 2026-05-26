#!/bin/bash
set -euo pipefail

script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
param_dir="${script_dir}/../param"
src_path="${script_dir}"
thirdparty_root="${script_dir}/../../thirdparty/protobuf"
arch=$(uname -m)

case "${arch}" in
    aarch64|arm64)
        platform_lib_dir="aarch64"
        ;;
    x86_64|amd64)
        platform_lib_dir="x86_64"
        ;;
    *)
        echo "Unsupported architecture: ${arch}" >&2
        exit 1
        ;;
esac

bundled_protoc="${thirdparty_root}/bin/${platform_lib_dir}/protoc"
bundled_lib_dir="${thirdparty_root}/lib/${platform_lib_dir}"

if [[ -x "${bundled_protoc}" ]]; then
    export LD_LIBRARY_PATH="${bundled_lib_dir}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
    protoc_bin="${bundled_protoc}"
elif command -v protoc >/dev/null 2>&1; then
    protoc_bin=$(command -v protoc)
else
    echo "protoc not found. Expected bundled protoc at ${bundled_protoc} or protoc in PATH." >&2
    exit 1
fi

mkdir -p "${param_dir}"
rm -f "${param_dir}"/*

shopt -s nullglob
proto_files=("${src_path}"/*.proto)
shopt -u nullglob

if [[ ${#proto_files[@]} -eq 0 ]]; then
    echo "No .proto files found in ${src_path}" >&2
    exit 1
fi

for proto_file in "${proto_files[@]}"; do
    "${protoc_bin}" -I"${src_path}" --cpp_out="${param_dir}" "${proto_file}"
done

output_path=$(realpath "${param_dir}")
echo "Generation successful, results saved in ${output_path}"
