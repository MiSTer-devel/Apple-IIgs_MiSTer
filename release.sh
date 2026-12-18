#!/bin/sh
# Stage the last Quartus build as a dated release, gated on timing closure.
#
# Quartus calls a compile "successful" even when it fails timing (a timing
# miss is a Critical Warning), and still writes output_files/Apple-IIgs.rbf.
# This script refuses to stage an RBF unless vsim/check_timing.sh passes.
#
#   ./release.sh             -> releases/Apple-IIgs_YYYYMMDD.rbf (or next free letter suffix)
#   ./release.sh bender-beta -> releases/Apple-IIgs-bender-beta_YYYYMMDD.rbf
set -eu
cd "$(dirname "$0")"

RBF=output_files/Apple-IIgs.rbf
SOF=output_files/Apple-IIgs.sof

[ -f "$RBF" ] || { echo "*** no $RBF: run quartus_sh --flow compile Apple-IIgs first"; exit 1; }

if [ "$(stat -c %Y "$RBF")" -gt "$(stat -c %Y output_files/Apple-IIgs.sta.summary)" ]; then
	echo "*** $RBF is newer than the timing summary: its timing is unverified, re-run STA"
	exit 1
fi

echo "== timing gate =="
vsim/check_timing.sh || { echo; echo "*** release REFUSED: timing not closed"; exit 1; }

day=$(date +%Y%m%d)
if [ $# -ge 1 ]; then
	out="releases/Apple-IIgs-$1_${day}.rbf"
else
	out="releases/Apple-IIgs_${day}.rbf"
	[ -e "$out" ] && for s in a b c d e f g h i j k l m n o p q r s t u v w x y z; do
		out="releases/Apple-IIgs_${day}${s}.rbf"; [ -e "$out" ] || break
	done
fi
[ -e "$out" ] && { echo "*** $out already exists"; exit 1; }

cp "$RBF" "$out"
echo
echo "staged $out  ($(stat -c %s "$out") bytes, from $(date -r "$SOF" '+%Y-%m-%d %H:%M'))"
