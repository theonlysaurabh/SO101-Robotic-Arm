# Calibration Backup & Maintenance

Back up Leader and Follower calibration JSON files immediately after `lerobot-calibrate`:

```powershell
mkdir C:\so101\calibration-backup
copy $env:USERPROFILE\.cache\huggingface\lerobot\calibration\robots\so101_follower\*.json C:\so101\calibration-backup\
copy $env:USERPROFILE\.cache\huggingface\lerobot\calibration\teleoperators\so101_leader\*.json C:\so101\calibration-backup\
```

Recalibrate whenever a joint is dismantled, a splined servo horn is refitted, a motor is replaced, or a consistent angular offset appears between arms.
