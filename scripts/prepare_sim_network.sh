#!/usr/bin/env bash
# Keep one simulation domain's localhost UDP inside Linux on mirrored-mode WSL.
# No firewall changes, no external interfaces, no persistent network files.
set -euo pipefail
domain="${ROS_DOMAIN_ID:-98}"
check_only=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --domain-id) domain="${2:?Specify a ROS domain ID}"; shift 2 ;;
    --check-only) check_only=true; shift ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done
[[ "$domain" =~ ^[0-9]+$ ]] && ((domain >= 1 && domain <= 101)) || {
  echo 'Simulation requires a nonzero ROS domain ID in [1, 101]' >&2; exit 2;
}
first_port=$((7400 + 250 * domain))
last_port=$((first_port + 249))
data_port=$((first_port + 11))
route="$(ip route get 127.0.0.1 ipproto udp dport "$data_port")"
if [[ "$route" == local\ 127.0.0.1\ dev\ lo* ]]; then
  echo "ROS domain $domain localhost UDP already routes inside Linux ($first_port-$last_port)"
  exit 0
fi
if [[ "$route" != *'dev loopback0 table 127'* ]] || ! grep -qi microsoft /proc/sys/kernel/osrelease; then
  echo "Unexpected localhost UDP route; inspect before changing it: $route" >&2
  exit 1
fi
if [[ "$check_only" == true ]]; then
  echo "WSL forwards this domain's localhost UDP to Windows: $route" >&2
  exit 1
fi
if [[ "$EUID" -eq 0 ]]; then
  privilege=()
else
  privilege=(sudo -n)
fi
"${privilege[@]}" ip rule add priority 0 to 127.0.0.0/8 ipproto udp \
  dport "$first_port-$last_port" lookup local
route="$(ip route get 127.0.0.1 ipproto udp dport "$data_port")"
[[ "$route" == local\ 127.0.0.1\ dev\ lo* ]] || {
  echo "Local simulation route verification failed: $route" >&2; exit 1;
}
echo "Prepared temporary Linux-local UDP route for ROS domain $domain ($first_port-$last_port)"
echo "Undo: sudo ip rule del priority 0 to 127.0.0.0/8 ipproto udp dport $first_port-$last_port lookup local"
