#!/bin/bash
set -eu
host=$(ssh -G "${1:-xr-desktop-arms-2}" 2>/dev/null | awk '$1=="hostname" { print $2; exit }')
[[ "$host" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || exit 1
open "http://$host:8088/"
