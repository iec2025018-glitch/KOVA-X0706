#!/bin/bash
cd $(dirname $(realpath $0))
until grep -q COURSES_DONE courses.txt; do sleep 20; done
export MASQ_WF_TEST_POSLIMIT=0.5
sed 's/res_\$N.json/res_posmode_0.5.json/; s/TAG=wf_\$N/TAG=wf_posmode_0.5/' run.sh > run_pos.sh; chmod +x run_pos.sh
./run_pos.sh default false > out_posmode_0.5.txt 2>&1
echo POS_DONE >> out_posmode_0.5.txt
