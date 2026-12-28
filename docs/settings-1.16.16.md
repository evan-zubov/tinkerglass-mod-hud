# Rendering settings test on Goggles 3

Tested v1.16.16 (2caaa3a166ce4e56075349589be29d24c490d9e7) with TinkerGlass 0.5.0-dev-965db8e0 and firmware 01.00.1600. The installed shared library matched the local archive. Tests used the actual settings console via tg ui over ADB, with the aircraft OSD disconnected.

| Console operation | Observed on reopening the HUD page |
|---|---|
| Upgrade from v1.16.15 with acknowledged Direct | Direct retained |
| Save Platform via Back | Platform, both rendering overrides removed from disk |
| Choose Direct again | Acknowledgement off |
| Apply Direct without acknowledgement and reopen | Platform |
| Leave unconfirmed Direct via Back and reopen | Platform |
| Confirm Direct via Back and reopen | Direct, acknowledgement on |
| Reboot goggles and reopen | Direct, acknowledgement on, all seven modules healthy |

The original ten config files matched after restoring Direct. The service dji_arhome was already stopped before installation, stayed stopped across UI reloads and was running after a full reboot while waiting for OSD. No active plane, panel or flight performance was tested.

The consent label truncates both with and without focus. The console reports the full semantic label even though the bitmap clips it. The tests allowed one second for the settings watcher before reopening. Apply alone does not force the open editor to refresh.
