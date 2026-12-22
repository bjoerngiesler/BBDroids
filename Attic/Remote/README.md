# Remote (old): firmware for the Monaco remotes

> **Obsolete, kept for history.** This is the old firmware for the Monaco remotes. It is no longer maintained and
> can't drive the current droid firmware. The current remote firmware is Monaco Remotes in
> [BBRemotes](https://github.com/bjoerngiesler/BBRemotes) (`apps/MonacoRemotes`). The current D-O firmware is
> [DODroid](../../DODroid). To switch, see
> [Converting from the old DODroid firmware](../../DODroid/doc/converting-from-old-dodroid.md).

It builds against the current LibBB from GitHub (`pio run -e remote`), with warnings: the `-Werror` flag was removed
when it moved to the Attic, because newer ESP32 compilers warn about code that older ones accepted.
