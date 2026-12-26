# For the scripts that work on the SD card itself (formatsd.sh, chkfixsd.sh), which source this.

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
	return 1
}
