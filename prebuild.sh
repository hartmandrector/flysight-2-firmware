#!/bin/bash

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

GIT_TAG=$(git -C "${SCRIPT_DIR}" describe --tags --always)

cat << EOF > "${SCRIPT_DIR}/FlySight/version.h"
#ifndef VERSION_H
#define VERSION_H

#define GIT_TAG "${GIT_TAG}"

#endif // VERSION_H
EOF

