#!/bin/sh

set -eu

if [ "$#" -ne 1 ]; then
    printf '사용법: sh %s <새 컴퓨터의 Ed25519 .pub 파일>\n' "$0" >&2
    exit 2
fi

# Forward only the two OpenSSH fields, never the comment or a private key.
public_key=$(awk '
    NF {
        if (++count != 1 || $1 != "ssh-ed25519" || $2 !~ /^[A-Za-z0-9+\/]+={0,2}$/)
            exit 1
        key = $1 " " $2
    }
    END { if (count != 1 || key == "") exit 1; print key }
' "$1") || { printf 'Ed25519 공개키 한 줄이 필요합니다.\n' >&2; exit 2; }
printf '%s\n' "$public_key" | ssh-keygen -lf - >/dev/null
blob=${public_key#ssh-ed25519 }

ssh -T -o BatchMode=yes poweron-pi "sh -s -- $blob" <<'ADD_KEY'
set -eu
umask 077

fail() { printf '%s\n' "$*" >&2; exit 1; }

overlay=
for media in /media/*; do
    candidate="$media/poweron-pi.apkovl.tar.gz"
    [ -f "$candidate" ] || continue
    [ -z "$overlay" ] || fail '부팅 설정 파일이 여러 개입니다.'
    overlay=$candidate
done
[ -n "$overlay" ] || fail '부팅 USB에서 poweron-pi.apkovl.tar.gz를 찾지 못했습니다.'
media=${overlay%/*}
mount_info=$(awk -v path="$media" '$2 == path && $3 == "vfat" { print $1, $4 }' /proc/mounts)
[ -n "$mount_info" ] || fail '설정 파일이 마운트된 FAT USB에 있지 않습니다.'
device=${mount_info%% *}
mount_flags=${mount_info#* }

lock=/run/poweron-add-ssh-key.lock
mkdir "$lock" || fail '다른 공개키 등록이 진행 중입니다.'
restore_ro=
usb_stage=
live_stage=
cleanup() {
    [ -z "$usb_stage" ] || rm -f "$usb_stage"
    [ -z "$live_stage" ] || rm -f "$live_stage"
    if [ -n "$restore_ro" ]; then
        mount -o remount,ro "$device" "$media" || printf 'USB를 읽기 전용으로 되돌리지 못했습니다.\n' >&2
    fi
    rm -rf "$lock"
}
trap cleanup EXIT
trap 'exit 1' HUP INT TERM

append_key() {
    file=$1
    blob=$2
    if ! awk -v blob="$blob" '
        $0 !~ /^[[:space:]]*#/ {
            for (i = 1; i < NF; i++)
                if ($i == "ssh-ed25519" && $(i+1) == blob) found = 1
        }
        END { exit !found }
    ' "$file"; then
        printf '\nssh-ed25519 %s\n' "$blob" >> "$file"
    fi
}

tree="$lock/overlay"
mkdir "$tree"
tar -tzf "$overlay" > "$lock/members"
tar -xpzf "$overlay" -C "$tree" --numeric-owner
saved="$tree/root/.ssh/authorized_keys"
live=/root/.ssh/authorized_keys
[ -f "$saved" ] && [ -f "$live" ] || fail '기존 authorized_keys 파일을 찾지 못했습니다.'
append_key "$saved" "$1"
live_stage=$(mktemp /root/.ssh/.authorized_keys.XXXXXX)
cat "$live" > "$live_stage"
append_key "$live_stage" "$1"

# Keep the original boot overlay members, including Alpine's boot-service marker.
tar -c -z -f "$lock/checked.tar.gz" -C "$tree" --no-recursion -T "$lock/members"
tar -xzOf "$lock/checked.tar.gz" root/.ssh/authorized_keys | cmp "$saved" -
case ",$mount_flags," in
    *,ro,*)
        mount -o remount,rw "$device" "$media"
        restore_ro=1
        ;;
esac
usb_stage=$(mktemp "$media/.poweron-ssh-key.XXXXXX")
cp "$lock/checked.tar.gz" "$usb_stage"
cmp "$lock/checked.tar.gz" "$usb_stage"
sync
mv -f "$usb_stage" "$overlay"
usb_stage=
sync
mv -f "$live_stage" "$live"
live_stage=
printf '공개키를 Pi와 부팅 USB에 저장했습니다.\n'
ADD_KEY
