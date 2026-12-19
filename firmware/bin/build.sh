#!/usr/bin/env bash
# Builds the firmware. The Makefile runs this inside the build container, with
#   TARGETS        what to build (the names in the loop below)
#   CONTROLLER     nice_nano (the default) or puchi_ble
#   /app/config    firmware/config
#   /app/firmware  firmware/build
#   BIN            where odyssey-<name>.uf2 goes

set -eu

TIMESTAMP="${TIMESTAMP:-$(date -u +"%Y%m%d%H%M")}"
COMMIT="${COMMIT:-xxxxxx}"
TARGETS="${TARGETS:-left right reset oled_left oled_right}"
CONTROLLER="${CONTROLLER:-nice_nano}"
# the files for the nice!nano are odyssey-<name>.uf2, those for the Puchi-BLE odyssey-puchi-<name>.uf2
case "${CONTROLLER}" in
    nice_nano) PREFIX=odyssey ;;
    puchi_ble) PREFIX=odyssey-puchi ;;
    *)
        echo "unknown controller ${CONTROLLER}: nice_nano or puchi_ble" >&2
        exit 1
        ;;
esac
BOARD="${CONTROLLER}//zmk"
OUT="./firmware"
BIN="${BIN:-${OUT}}"
mkdir -p "${BIN}"
# The container runs as root: give the outputs to the owner of config/, the user who runs it. (In rootless
# Podman that is root in here, so a user id from outside would be wrong.)
trap 'chown -R --reference=config "${OUT}" "${BIN}"' EXIT

# the left half talks to the computer, so it has ZMK Studio (the keymap editor)
LEFT=(-S studio-rpc-usb-uart -- -DCONFIG_ZMK_STUDIO=y)
PORTRAIT=-DCONFIG_ODYSSEY_OLED_PORTRAIT=y

# build NAME SHIELDS [extra west args] [-- extra cmake args]
build() {
    local name=$1 shields=$2
    shift 2
    local dir="build/${CONTROLLER}-${name}"
    west build -s zmk/app -p -d "${dir}" -b "${BOARD}" "$@" \
        -DZMK_CONFIG="${PWD}/config" -DSHIELD="${shields}"
    grep -vE '(^#|^$)' "${dir}/zephyr/.config" | sort > "${OUT}/${CONTROLLER}-${name}.config"
    cp "${dir}/zephyr/zephyr.dts" "${OUT}/${CONTROLLER}-${name}.dts"
    cp "${dir}/zephyr/zmk.uf2" "${OUT}/${TIMESTAMP}-${COMMIT}-${CONTROLLER}-${name}.uf2"
    cp "${dir}/zephyr/zmk.uf2" "${BIN}/${PREFIX}-${name}.uf2"
}

# ZMK fixes that the pinned commit lacks: config/patches/zmk/*.patch, applied to this container's copy of ZMK
shopt -s nullglob
for patch in config/patches/zmk/*.patch; do
    git -C zmk apply "${PWD}/${patch}"
done
shopt -u nullglob

for target in ${TARGETS}; do
    case "${target}" in
        left) build left "odyssey_left" "${LEFT[@]}" ;;
        right) build right "odyssey_right" -- ;;
        reset) build settings_reset "settings_reset" -- ;;
        # with a display; flip: its picture upside down
        oled_left) build left_oled "odyssey_left odyssey_oled" "${LEFT[@]}" ;;
        oled_right) build right_oled "odyssey_right odyssey_oled" -- ;;
        oled_left_flip)
            build left_oled_flip "odyssey_left odyssey_oled odyssey_oled_flip" "${LEFT[@]}"
            ;;
        oled_left_portrait)
            build left_oled_portrait "odyssey_left odyssey_oled" "${LEFT[@]}" "${PORTRAIT}"
            ;;
        oled_right_portrait)
            build right_oled_portrait "odyssey_right odyssey_oled" -- "${PORTRAIT}"
            ;;
        oled_right_portrait_flip)
            build right_oled_portrait_flip "odyssey_right odyssey_oled odyssey_oled_flip" \
                -- "${PORTRAIT}"
            ;;
        *)
            echo "unknown target ${target}" >&2
            exit 1
            ;;
    esac
done
