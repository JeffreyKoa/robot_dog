#!/bin/bash
script_dir=$(dirname $0)
echo "script dir: $script_dir"

if [ $# -ne 1 ]; then
    echo "Usage: $0 <bin_file_path>"
    echo "Example: $0 ~/maps/test/map_20260711_112535.bin"
    exit 1
fi

src_file_path=$1

suffix=${src_file_path:0-4:4}
echo $suffix

if [ $suffix != ".bin" ]; then
    echo "the file ${src_file_path} is not a bin file"
    exit 2
fi

# replace bin to ply
ply_file_path=${src_file_path/%bin/ply}
echo $ply_file_path

# check plateform
pp=`dpkg --print-architecture`
echo $pp

cmd="${script_dir}/map_to_ply_${pp} ${src_file_path} ${ply_file_path}"
echo "${cmd}"
$cmd
code=$?

if [ $code -ne 0 ]; then
    echo "map to ply error, exit code: ${code}"
    exit 3
fi

# remove .bin
map_file_path=${src_file_path/%.bin}
cmd2="ros2 launch pcd2pgm pcd2pgm.launch.py file_path:=${ply_file_path} map_file_name:=${map_file_path}"
echo "${cmd2}"
$cmd2
