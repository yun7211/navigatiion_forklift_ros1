#!/usr/bin/env bash
set -euo pipefail

xacro cititruck.xacro > /tmp/cititruck.xml
echo "Generated /tmp/cititruck.xml"
