#!/usr/bin/env bash
# Sample system load once a second into a CSV, for DURATION seconds.
#
#   bench/collect.sh OUT.csv DURATION [CONTAINER]
#
# On a Jetson it records tegrastats (CPU, RAM, GPU load, power, temperatures)
# verbatim plus parsed columns. Elsewhere it uses /proc and nvidia-smi.
# With CONTAINER, it also records that container's CPU and memory from
# `docker stats` (DOCKER may be set to "sudo docker").
set -uo pipefail
out="$1"; duration="$2"; container="${3:-}"
docker_cmd=(${DOCKER:-docker})

echo "t,cpu_pct,ram_used_mb,ram_total_mb,gpu_pct,gpu_mem_mb,power_mw,temp_c,container_cpu,container_mem,raw" > "${out}"

cpu_sample() { awk '/^cpu /{print $2+$3+$4+$6+$7+$8, $5}' /proc/stat; }

if command -v tegrastats >/dev/null 2>&1; then
    tegrastats --interval 1000 | head -n "${duration}" | while read -r line; do
        ram_used=$(sed -nE 's/.*RAM ([0-9]+)\/([0-9]+)MB.*/\1/p' <<<"${line}")
        ram_total=$(sed -nE 's/.*RAM ([0-9]+)\/([0-9]+)MB.*/\2/p' <<<"${line}")
        cpu=$(grep -oE 'CPU \[[^]]*\]' <<<"${line}" | grep -oE '[0-9]+%' | tr -d % \
              | awk '{s+=$1; n++} END {if (n) printf "%.1f", s/n}')
        gpu=$(sed -nE 's/.*GR3D_FREQ ([0-9]+)%.*/\1/p' <<<"${line}")
        power=$(sed -nE 's/.*VDD_IN ([0-9]+)mW.*/\1/p' <<<"${line}")
        temp=$(grep -oE 'tj@[0-9.]+C' <<<"${line}" | grep -oE '[0-9.]+')
        cstats=""
        [[ -n "${container}" ]] && cstats=$("${docker_cmd[@]}" stats --no-stream \
            --format '{{.CPUPerc}},{{.MemUsage}}' "${container}" 2>/dev/null | tr -d ' ')
        echo "$(date +%s.%N),${cpu},${ram_used},${ram_total},${gpu},,${power},${temp},${cstats:-,},\"${line}\"" >> "${out}"
    done
else
    read -r busy0 idle0 < <(cpu_sample)
    for _ in $(seq "${duration}"); do
        sleep 1
        read -r busy1 idle1 < <(cpu_sample)
        cpu=$(awk -v b=$((busy1-busy0)) -v i=$((idle1-idle0)) 'BEGIN{if (b+i) printf "%.1f", 100*b/(b+i)}')
        busy0=$busy1; idle0=$idle1
        read -r total avail < <(awk '/MemTotal/{t=$2} /MemAvailable/{a=$2} END{print int(t/1024), int(a/1024)}' /proc/meminfo)
        # Only numbers: nvidia-smi prints its errors (e.g. a driver/library
        # mismatch) on stdout, which must not land in a numeric column.
        gpu=$(nvidia-smi --query-gpu=utilization.gpu,memory.used,power.draw,temperature.gpu \
              --format=csv,noheader,nounits 2>/dev/null | head -n 1 | tr -d ' ' \
              | grep -E '^[0-9.]+,[0-9.]+,([0-9.]+|\[N/A\]),[0-9.]+$' | sed 's/\[N\/A\]//')
        IFS=, read -r gpu_pct gpu_mem power_w temp <<<"${gpu:-,,,}"
        power_mw=$(awk -v w="${power_w}" 'BEGIN{if (w != "") printf "%d", w*1000}')
        cstats=""
        [[ -n "${container}" ]] && cstats=$("${docker_cmd[@]}" stats --no-stream \
            --format '{{.CPUPerc}},{{.MemUsage}}' "${container}" 2>/dev/null | tr -d ' ')
        echo "$(date +%s.%N),${cpu},$((total-avail)),${total},${gpu_pct},${gpu_mem},${power_mw},${temp},${cstats:-,}," >> "${out}"
    done
fi
