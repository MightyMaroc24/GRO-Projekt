#!/bin/sh
SO_PATH="custom_kinematic/"
DIR_TO_SEARCH="kinematic/"
echo $DIR_TO_SEARCH
echo "Start copying .so files to $SO_PATH"
FILES="$(find $DIR_TO_SEARCH -name "*.so")"
echo "Detected files: \n$FILES"
$(mkdir -p $SO_PATH)
$(cp $FILES $SO_PATH)
echo "Copied files: $(ls $SO_PATH)"
