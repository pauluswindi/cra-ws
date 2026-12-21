#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

usage() {
  cat <<EOF
Usage:
  ./build.sh                        Mode interaktif (pilih mode build & package)
  ./build.sh [-r|-d] all            Build semua package (Release / Debug)
  ./build.sh [-r|-d] <pkg1> <pkg2>  Build package tertentu (mendukung prefix unik, mis. ser -> servo)
  ./build.sh --completion           Cetak script Bash Tab completion

Options:
  -r, --release   Build dengan CMAKE_BUILD_TYPE=Release (default)
  -d, --debug     Build dengan CMAKE_BUILD_TYPE=Debug
  --completion    Cetak script completion untuk: source <(./build.sh --completion)
  -h, --help      Tampilkan bantuan ini
EOF
}

print_completion() {
  cat <<'EOF'
_build_sh_complete() {
  local cur="${COMP_WORDS[COMP_CWORD]}"
  if [[ "$cur" == -* ]]; then
    COMPREPLY=( $(compgen -W "-r -d --release --debug -h --help" -- "$cur") )
    return
  fi
  local pkgs
  pkgs=$(colcon list --names-only 2>/dev/null | sort)
  if [[ -z "$pkgs" ]]; then
    pkgs="msgs servo motion cra planning vision simulation azure_kinect_ros_driver"
  fi
  COMPREPLY=( $(compgen -W "all $pkgs" -- "$cur") )
}
complete -F _build_sh_complete ./build.sh build.sh
EOF
}

available_pkgs=()
load_packages() {
  if [[ ${#available_pkgs[@]} -gt 0 ]]; then
    return
  fi
  mapfile -t available_pkgs < <(colcon list --names-only 2>/dev/null | sort)
  if [[ ${#available_pkgs[@]} -eq 0 ]]; then
    available_pkgs=(msgs servo motion cra planning vision simulation azure_kinect_ros_driver)
  fi
}

resolve_package() {
  local token="$1"
  load_packages

  local pkg
  for pkg in "${available_pkgs[@]}"; do
    if [[ "$pkg" == "$token" ]]; then
      echo "$pkg"
      return 0
    fi
  done

  local matches=()
  for pkg in "${available_pkgs[@]}"; do
    if [[ "$pkg" == "$token"* ]]; then
      matches+=("$pkg")
    fi
  done

  if [[ ${#matches[@]} -eq 1 ]]; then
    echo "${matches[0]}"
    return 0
  elif [[ ${#matches[@]} -gt 1 ]]; then
    echo "Prefix '$token' ambigu, cocok dengan: ${matches[*]}" >&2
    return 1
  else
    echo "Package '$token' tidak ditemukan. Tersedia: ${available_pkgs[*]}" >&2
    return 1
  fi
}

build_type=""
selected_pkgs=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -r|--release) build_type="Release"; shift ;;
    -d|--debug)   build_type="Debug"; shift ;;
    --completion) print_completion; exit 0 ;;
    -h|--help)    usage; exit 0 ;;
    *)            selected_pkgs+=("$1"); shift ;;
  esac
done

# Interactive build type selection
if [[ -z "$build_type" ]]; then
  if [[ ${#selected_pkgs[@]} -gt 0 ]]; then
    build_type="Release"
  else
    echo "=== Pilih Mode Build ==="
    echo "  1) Release (default)"
    echo "  2) Biasa / Debug"
    read -rp "Pilihan [1/2]: " mode_choice
    case "${mode_choice:-1}" in
      1|"") build_type="Release" ;;
      2)    build_type="Debug" ;;
      *)    echo "Pilihan tidak valid: $mode_choice" >&2; exit 1 ;;
    esac
  fi
fi

# Interactive package selection
if [[ ${#selected_pkgs[@]} -eq 0 ]]; then
  load_packages

  echo ""
  echo "=== Pilih Package ==="
  echo "  0) Semua package"
  for i in "${!available_pkgs[@]}"; do
    printf "  %d) %s\n" "$((i + 1))" "${available_pkgs[$i]}"
  done

  read -rp "Masukkan 0, nomor (pisahkan spasi), atau nama/prefix package [0]: " pkg_input
  pkg_input="${pkg_input:-0}"

  if [[ "$pkg_input" == "0" || "$pkg_input" == "all" ]]; then
    selected_pkgs=("all")
  else
    for token in $pkg_input; do
      if [[ "$token" =~ ^[0-9]+$ ]]; then
        idx=$((token - 1))
        if (( idx < 0 || idx >= ${#available_pkgs[@]} )); then
          echo "Nomor package tidak valid: $token" >&2
          exit 1
        fi
        selected_pkgs+=("${available_pkgs[$idx]}")
      else
        resolved="$(resolve_package "$token")"
        selected_pkgs+=("$resolved")
      fi
    done
  fi
else
  if [[ ! ( ${#selected_pkgs[@]} -eq 1 && "${selected_pkgs[0]}" == "all" ) ]]; then
    resolved_pkgs=()
    for token in "${selected_pkgs[@]}"; do
      resolved="$(resolve_package "$token")"
      resolved_pkgs+=("$resolved")
    done
    selected_pkgs=("${resolved_pkgs[@]}")
  fi
fi

cmd=(colcon build --symlink-install)
if [[ ! ( ${#selected_pkgs[@]} -eq 1 && "${selected_pkgs[0]}" == "all" ) ]]; then
  cmd+=(--packages-select "${selected_pkgs[@]}")
fi
cmd+=(--cmake-args "-DCMAKE_BUILD_TYPE=${build_type}")

echo ""
echo "Menjalankan: ${cmd[*]}"
exec "${cmd[@]}"
