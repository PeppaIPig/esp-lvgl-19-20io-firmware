#!/bin/bash
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$DIR"
"$DIR/upload_drivers.sh" "$@"
echo ""
read -p "按回车键退出..."
