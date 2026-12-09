# Own update server (GitHub Pages)

Update repo: https://github.com/lsteiner13/breezedudeGS_firmware, served by
GitHub Pages (Settings -> Pages -> deploy from branch, root; the repo must be
public for that on a free account).

Stations read a manifest (JSON array, one entry per channel) from
`CONFIG_BDGS_FW_MANIFEST_URL` and install `bin` (firmware) and `www` (web UI) of
the entry whose `type` is `<prefix>-<channel>`, if its version is higher.
`bin` and `www` may be complete `https://` URLs.

## Layout: one folder = one update link

```
normal/manifest.json
normal/gs/stable/<version>/firmware.bin, www.bin
captive/manifest.json
captive/gs/stable/<version>/firmware.bin, www.bin
```

| Build | Manifest URL | How |
|---|---|---|
| normal | `https://lsteiner13.github.io/breezedudeGS_firmware/normal/manifest.json` | default in `main/Kconfig.projbuild` |
| captive portal | `https://lsteiner13.github.io/breezedudeGS_firmware/captive/manifest.json` | `sdkconfig.defaults.captive` overlay |

A build only follows the manifest compiled into it, so the two never see each
other's releases.

## Release (by hand)

1. Raise `CONFIG_APP_PROJECT_VER` (numeric only, e.g. `0.7.5.1`), `idf.py build`,
   `python tools/make_release.py` (captive: with `--build build.captive`).
2. Copy `release/<version>/firmware.bin` and `www.bin` to
   `<folder>/gs/stable/<version>/` (and `beta` if used) in the update repo.
3. Put the entry into `<folder>/manifest.json` - `make_release.py` writes it as
   `manifest-<channel>.json` with host/port, but here complete URLs are needed.
   Replace the entry of the same `type`:

```json
[
  {
    "type": "bd-gs-stable",
    "version": "0.7.5.1",
    "bin": "https://lsteiner13.github.io/breezedudeGS_firmware/captive/gs/stable/0.7.5.1/firmware.bin",
    "www": "https://lsteiner13.github.io/breezedudeGS_firmware/captive/gs/stable/0.7.5.1/www.bin"
  }
]
```

4. Commit and push. Pages caches for about 10 minutes.

The first image of a station is flashed by cable (`all-in-one.bin`); after that it
updates itself from its own folder.
