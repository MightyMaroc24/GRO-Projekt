#!/bin/bash
release_name=$(git describe --tags --abbrev=0)_$(git rev-parse --short HEAD)
os_release="$(. /etc/os-release && echo "${NAME//[ \/]}${VERSION_CODENAME}")"
echo "$os_release"
echo "$hash"
rm -rf dist/
pyrcc5 resources.qrc -o resources_rc.py
mv resources_rc.py resources/
pyinstaller -n gro_${release_name}_${os_release}.exe --onefile app.py
