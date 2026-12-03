#!/bin/sh

cd "$(dirname "$0")" && vivado -mode batch -nojournal -nolog -source ./usdr_top_35t.tcl
