# Fonts (vendored for MaxScope)

Both are under the SIL Open Font License 1.1, see `LICENSE`. They are served
from here so the viewer looks the same offline and on any machine. `style.css`
loads them, and its `--font-ui` and `--font-mono` tokens pick which is used.

- `SourceSansPro-Regular.ttf`, `SourceSansPro-SemiBold.ttf`: version 2.021,
  unchanged, from the Android SDK's `platforms/android-29/data/fonts`. Keep them
  unconverted: "Source" is a reserved font name.
- `GeistMono-latin.woff2`: version 1.401, variable weight, Latin subset, unchanged,
  from `next` 16.2.10 (`dist/next-devtools/server/font/geist-mono-latin.woff2`).
