#!/bin/sh
# Pixel regression check for refactors that must not change how the demos look.
#
#   scripts/regress.sh shoot <base-url> <outdir> <tag> <name>...
#       Opens <base-url>/<name>/?embed=1 three times (fresh load each time), waits, saves the canvas as
#       <outdir>/<name>.<tag>-1.png, -2.png and -3.png. Baseline = live site, after = a local preview server.
#   scripts/regress.sh compare <outdir> <baseline-tag> <after-tag> <name>...
#       Pixels that differ between shots of the same build (baseline or after) are animation noise and get masked.
#       Baseline shot i is compared to after shot i for i = 1..3 outside that mask: a regression is a pixel that is
#       stable within each build and differs between the builds in all three pairs. Specks smaller than REGRESS_BLOB pixels
#       (default 40, e.g. one bird clipped at the field edge) are dropped, a shifted label is hundreds. Prints the number of
#       differing pixels per demo, writes <outdir>/<name>.diff.png (white = regression) and exits 1 if any
#       demo is above REGRESS_LIMIT pixels (default 0).
#
# Baseline and after must be served the same way (both from localhost): animations that depend on the load time
# never line up between a page loaded over the network and one loaded locally. Baseline = a copy of the live site:
#   rsync -a malura.de:/srv/www/demos/ build/live-baseline/ && uv run python -m http.server 8181 -d build/live-baseline
#
# Needs playwright-cli and ImageMagick (magick) on the Mac. Screenshots are never deleted.
set -eu
MODE=${1:?usage: regress.sh shoot|compare ...}
shift
SESSION=${REGRESS_SESSION:-regress}
WAIT=${REGRESS_WAIT:-4}
LIMIT=${REGRESS_LIMIT:-0}
BLOB=${REGRESS_BLOB:-40}

shoot() {
    base=$1 out=$2 tag=$3
    shift 3
    mkdir -p "$out"
    playwright-cli -s="$SESSION" open "about:blank" > /dev/null 2>&1
    for name in "$@"; do
        wait=$WAIT
        [ -f "$name/main.py" ] && wait=$((WAIT * 3))
        for n in 1 2 3; do
            playwright-cli -s="$SESSION" goto "$base/$name/?embed=1" > /dev/null 2>&1
            sleep "$wait"
            playwright-cli -s="$SESSION" screenshot canvas --filename "$out/$name.$tag-$n.png" > /dev/null 2>&1
        done
        echo "shot $name"
    done
    playwright-cli -s="$SESSION" close > /dev/null 2>&1 || true
}

compare() {
    out=$1 btag=$2 atag=$3
    shift 3
    bad=0
    for name in "$@"; do
        b1=$out/$name.$btag-1.png b2=$out/$name.$btag-2.png b3=$out/$name.$btag-3.png
        a1=$out/$name.$atag-1.png a2=$out/$name.$atag-2.png a3=$out/$name.$atag-3.png
        for f in "$b1" "$b2" "$b3" "$a1" "$a2" "$a3"; do
            [ -f "$f" ] || { echo "$name: fehlt $f"; bad=1; continue 2; }
        done
        mask=$out/$name.mask.png diff=$out/$name.diff.png
        # noise = pixel that differs between two shots of the SAME build (animation), baseline or after
        magick \( "$b1" "$b2" -compose difference -composite -colorspace gray -threshold 3% \) \
            \( "$b1" "$b3" -compose difference -composite -colorspace gray -threshold 3% \) \
            \( "$a1" "$a2" -compose difference -composite -colorspace gray -threshold 3% \) \
            \( "$a1" "$a3" -compose difference -composite -colorspace gray -threshold 3% \) \
            -compose Lighten -composite -morphology Dilate Disk:2 "$mask"
        # a regression differs at the same pixel in every pair (baseline i against after i), noise does not
        magick \( "$b1" "$a1" -compose difference -composite -colorspace gray -threshold 3% \) \
            \( "$b2" "$a2" -compose difference -composite -colorspace gray -threshold 3% \) \
            \( "$b3" "$a3" -compose difference -composite -colorspace gray -threshold 3% \) \
            -compose Multiply -composite \
            \( "$mask" -negate \) -compose Multiply -composite \
            -define connected-components:area-threshold="$BLOB" -connected-components 8 -threshold 0 "$diff"
        px=$(magick "$diff" -format '%[fx:round(mean*w*h)]' info:)
        masked=$(magick "$mask" -format '%[fx:round(mean*100)]' info:)
        flag=ok where=""
        if [ "$px" -gt "$LIMIT" ]; then
            flag=REGRESSION
            bad=1
            where=" bei $(magick "$diff" -trim -format '%wx%h%O' info:)"
        fi
        echo "$name: $px px anders, Maske $masked % $flag$where"
    done
    return $bad
}

case $MODE in
    shoot) shoot "$@" ;;
    compare) compare "$@" ;;
    *) echo "usage: regress.sh shoot|compare ..." >&2; exit 2 ;;
esac
