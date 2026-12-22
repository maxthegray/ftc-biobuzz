---
name: match-shots
description: Use when the user wants to know which balls went in during a real match, asks to read shots off an event livestream or match video, or wants an event's logs named by match in Black Box ("mark Qual 9", "do this for the whole qualifier", "which log is playoff 3").
---

# Match shots

Name an event's runs by match, then mark each ball in or missed from the stream.
You judge every ball by eye; the tool lines the video up with the log and refuses
marks the log rules out. Results go in `robot-logs/` (not in git), where Black Box
shows them.

`T` below is `uv run -q tools/blackbox/match_video.py`; `--help` on any command lists its options.
Clips and pictures go in your scratch folder.

## 1. Name the matches

`T matches 2026/<event code> --video <stream link> --save`

Ask for the stream link if you don't have it (an event can have several: repeat
`--video`). The event code is in the event's address on ftcscout.org. This names
the runs in `labels.json`, keeping any name typed by hand. Only naming was asked
for? Stop here.

**NO LOG** means skip that match and tell the user: `make pull-logs` is theirs to
run, and the hub keeps only 30 logs.

## 2. Get the video

`T clip <link> <stream second> 200 q9.mp4`. The match starts up to 20 s after the
second `matches` prints. Look at a few whole frames first: the scoreboard can
be ours while the camera films the other field. Then the match wasn't filmed; say so.

## 3. Line it up

Each log has its own zero: the clip second at which its op-mode started.

1. A `strip` of the on-screen timer gives it to about 1 s (auto starts at 2:30).
2. `T bursts <log>` lists when each burst fed. Find a ball visibly leaving our
   robot and shift the zero until it leaves while feeding.
3. Check that zero on two more bursts. All must fit without moving it.

## 4. Read each burst

`T strip q9.mp4 <log second> b3.jpg --zero <zero>` from just before it fed to 1.5 s
after, whole frame first to find our robot (number plate, logged position), then
`--crop` to the CELL. `--fps 60` for anything unclear.

**Count the balls lying in the CELL before and after every burst.** The change must
equal your makes plus the partner's, less a tip. At the end of the match it must
equal the official `dcHivePollenNectar`. If it doesn't, a call is wrong: look again.

| It looks like a ball of ours | It is |
|---|---|
| Faint, inside the clear CELL, fades in mid-air, count unchanged | A reflection |
| Comes from beside a referee or a player | One being thrown back in |
| Starts away from where the log puts us | The partner's |
| Only the flywheel hints at it | Maybe nothing: hints find 2 balls in 3, and nearly half of them are false |

`leftSec` is when the ball leaves the turret, on the log's clock. For a launch you
can't see, time one you can from launch to some height, and subtract that from
when the hidden one passes the same height.

## 5. Save and report

`T mark <log> '<rows>'` (format in `--help`) replaces that log's marks.

- `made`, `missed` with a short `note` on how, or `unclear`.
- Fed but fired nothing: `"balls": []`.
- Can't be read: leave the burst out. It shows as unknown, never as a miss.

Report a table of misses with the cause the log shows (`override`, turret degrees
off target, moving), whether the count matched the official one, what you were
unsure of, and which matches had no log or no video.
