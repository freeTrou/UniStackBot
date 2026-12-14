#!/usr/bin/env bash
# Run each launch in its own process. Keep the logs even when a later case fails.
set -eu
e2e_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/e2e" && pwd)
cases=(smoke_sim_control verify_host_sim2real verify_host_morphology_switch
       verify_unified_access verify_real_estop_loopback verify_flight_recorder
       verify_r1_pro_multimorphology verify_supervisor verify_inline_rt verify_arm7_mujoco)
usage() { echo "Usage: $0 [--list] [--only pattern] [--skip pattern]"; }
list=false
only=''
skip=''
while (($#)); do
  case $1 in
    --list) list=true ;;
    --only|--skip)
      [[ -n ${2:-} && $2 != --* ]] || { usage >&2; exit 2; }
      if [[ $1 == --only ]]; then only=$2; else skip=$2; fi
      shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
  shift
done
selected=()
for name in "${cases[@]}"; do
  file=$name.sh
  [[ $file == *$only* ]] || continue
  [[ -z $skip || $file != *$skip* ]] || continue
  selected+=("$file")
done
if (("${#selected[@]}" == 0)); then echo "No matching tests" >&2; exit 2; fi
if $list; then printf '%s\n' "${selected[@]}"; exit 0; fi

logs=$(mktemp -d "${TMPDIR:-/tmp}/unistackbot_e2e.XXXXXXXX")
printf 'Logs: %s\n' "$logs"
passed=0
failed=0
format='%-36s %-6s %4s %7s  %s\n'
printf "$format" Test Status Code Time Log >"$logs/summary"
for file in "${selected[@]}"; do
  start=$SECONDS
  log="$logs/${file%.sh}.log"
  printf 'Running %s ... ' "$file"
  code=0
  bash "$e2e_dir/$file" >"$log" 2>&1 || code=$?
  elapsed=$((SECONDS-start))
  if ((code == 0)); then
    status=PASS
    ((passed+=1))
  else
    status=FAIL
    ((failed+=1))
  fi
  echo "$status (${elapsed}s)"
  printf "$format" "$file" "$status" "$code" "${elapsed}s" "$log" >>"$logs/summary"
done
echo "$passed PASS / $failed FAIL" >>"$logs/summary"
cat "$logs/summary"
((failed == 0))
