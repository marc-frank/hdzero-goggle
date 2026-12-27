# For the scripts that work on the SD card itself (formatsd.sh, chkfixsd.sh), which source this.

# The processes that have a file on the card open, for the log. (Files deleted since count too.)
sd_users() {
	for fd in /proc/[0-9]*/fd/*; do
		file=$(readlink "$fd" 2> /dev/null)
		case $file in /mnt/extsd/*) pid=${fd#/proc/}; pid=${pid%%/*}; echo "still open: $file by $(cat "/proc/$pid/comm") ($pid)" ;; esac
	done
}

# Has everything let go of the card and unmounts it. Fails if it is still mounted after that:
# then the card must be left alone, since something may still write to it.
sd_release() {
	# first the one that would start the record program again
	killall record.sh
	/mnt/app/app/record/gogglecmd -rec quit
	/mnt/app/app/record/gogglecmd -sds quit

	# A recording that has to be finished takes a few seconds. As long as any file on the card is
	# open, umount refuses.
	tries=0
	while [ $tries -lt 15 ]; do
		sleep 1
		if umount /mnt/extsd; then
			echo "Umounting SD Card: SUCCESS"
			return 0
		fi
		# not mounted in the first place: a card that cannot be read, which is what they are for
		if ! grep -q " /mnt/extsd " /proc/mounts; then
			echo "Umounting SD Card: was not mounted"
			return 0
		fi
		tries=$((tries + 1))
	done
	echo "Umounting SD Card: FAILURE"
	sd_users
	return 1
}

# Starts again what sd_release has ended; as rc.sh does, with the record program's log on the card if there
# is one.
sd_resume() {
	if [ -e /mnt/extsd/RECORD.log ]; then
		/mnt/app/script/record.sh >> /mnt/extsd/RECORD.log 2>&1 &
	else
		/mnt/app/script/record.sh &
	fi
	/mnt/app/app/record/sdstat &
}
