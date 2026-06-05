#!/usr/bin/env bash

set -e

for dir in src install external/glad; do
    if [ -d "$dir" ]; then
        echo "$dir/"
        find "$dir" -print | sed "s|^$dir/|  |" | sed "s|^$dir$||"
        echo
    else
        echo "$dir/ does not exist"
    fi
done