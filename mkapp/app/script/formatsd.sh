#!/bin/sh

source /mnt/app/app/record/record-env.sh
. /mnt/app/script/sd_release.sh

if [ -e /mnt/extsd/resource ]; then
    cp -r /mnt/extsd/resource /tmp/
fi

sd_release
RELEASED=$?

BLKDEV=/dev/mmcblk0p1
if [ ! -b "$BLKDEV" ]; then
    BLKDEV=/dev/mmcblk0
fi

rm -f /tmp/mkfs.result
if [ $RELEASED -eq 0 ]; then
    mkfs.vfat -F 32 "$BLKDEV" -n "HDZERO" > /tmp/mkfs.log 2>&1
    RESULT=$?
else
    echo "the card is still in use: not formatted" > /tmp/mkfs.log
    RESULT=1
fi
echo "mkfs result: $RESULT" >> /tmp/mkfs.log
echo $RESULT > /tmp/mkfs.result

if [ $RELEASED -eq 0 ]; then
    echo "Mounting SD Card"
    if mount "$BLKDEV" /mnt/extsd; then
        echo "Mounting SD Card: SUCCESS"
    else
        echo "Mounting SD Card: FAILURE"
    fi
fi
sleep 1

if [ -e /tmp/resource ]; then
    if [ $RELEASED -eq 0 ]; then
        cp -r /tmp/resource /mnt/extsd/
    fi
    rm -rf /tmp/resource
fi

/mnt/app/script/record.sh &
/mnt/app/app/record/sdstat &

