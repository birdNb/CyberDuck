#!/bin/bash
exec "$(dirname "$0")/start.sh" stop "$@"
