# D-Ov2Evo: building and flashing the software

D-O's firmware uses the Arduino framework, but it isn't built with the Arduino IDE. We use PlatformIO in Visual
Studio Code: PlatformIO downloads every library a project needs into that project's own folder, so projects with
different libraries don't get in each other's way. For larger Arduino projects that's the only manageable way.

## Install the tools

1. Install Visual Studio Code.
2. Install the PlatformIO extension for Visual Studio Code.

The [PlatformIO installation page for VS Code](https://platformio.org/install/ide?install=vscode) describes both
steps.

Also install a **Git client** ([downloads](https://git-scm.com/downloads)). Git manages our code, and PlatformIO
uses it to fetch the libraries from GitHub: [LibBB](https://github.com/bjoerngiesler/LibBB) and
[BBRemotes](https://github.com/bjoerngiesler/BBRemotes) are downloaded automatically, you don't need to get them
yourself.

## Download the software

On the [BBDroids page on GitHub](https://github.com/bjoerngiesler/BBDroids), click the green "Code" button and copy
the HTTPS URL.

<center>
	<img src="../../Documentation/Common/Github-Download-Software.png" width="500" />
</center>

Open Visual Studio Code. Its start page has "Clone Git Repository": choose it and paste the URL.

<center>
	<img src="../../Documentation/Common/VSCode-Clone-Git-Repo.png" width="500" />
</center>

VS Code asks for a folder to put the code in. Create a new empty folder for it. When the download is done and VS
Code asks whether to open the repository, **answer "No" or "Cancel"**: the repository holds several projects, and
you open the one you need.

Instead, use "Open" (or File > Open Folder) and open the `DODroid` folder. **Yes, you open a folder here, not a
file**: select the folder and click "Open".

<center>
	<img src="../../Documentation/Common/VSCode-Open.png" width="500" />
</center>

## Build and upload the D-O firmware

Build the main board first: see [Building the power and main boards](electronics-build.md).

1. **Create the password file before the first build.** The droid pairs only with remotes (and Monaco Deck) that use the same password. In VS Code, choose File > New File, type your droid password on the first line, and save the file as `bbr_password.txt` in the `DODroid` folder, next to `platformio.ini`. Use the same password as on your remotes. Without this file the build stops with a message saying so. Don't share the file; Git ignores it, so it isn't uploaded anywhere.
2. Wait until PlatformIO has finished setting up (the messages in the bottom right corner).
3. Connect the droid's MKR WiFi 1010 to the computer by USB.
4. Open the drop-down menu next to the build button in the top right corner and choose "Upload". This builds the firmware and uploads it.

<center>
	<img src="../../Documentation/Common/VSCode-Build.png" width="300" />
</center>

**Uploading new firmware erases the droid's pairing and any parameters you saved.** Write your parameters down
before you update, pair the remotes again afterwards, and set your parameters again.

## Build and upload the head board firmware

If your D-O has movable aerials, the head board (a QT Py ESP32-S2) needs its own firmware. Open the folder
`Utilities/AntennaI2CServer` instead of `DODroid`, connect the QT Py by USB, and choose "Upload".

## Build and upload the remote firmware

The remote firmware lives in its own repository, [BBRemotes](https://github.com/bjoerngiesler/BBRemotes). Download
it the same way as BBDroids, into its own folder next to it, and open its folder `apps/MonacoRemotes`. Optionally,
put a `bbr_password.txt` with your password there too: both remotes then start with it.

Both remotes get the same firmware; each one finds out by itself whether it is the left or the right one. Connect
the first remote by USB and choose "Upload".
- **Newer ESP32 boards** go into upload mode by themselves.
- **Older ESP32 boards:** if the upload fails with "no reply on serial port" or similar, put the board into bootloader mode by hand: press and hold the tiny button to the *right* of the USB connector (Boot), press and release the one to the *left* (Reset), then release Boot. Then choose "Upload" again. The buttons are tiny but clicky; you can feel when you press them properly.

Then do the same with the second remote. The left remote's display comes pre-flashed and needs no update.

Setting the password on the remotes, pairing them with each other and with the droid: see the
[Monaco Remotes guide](https://github.com/bjoerngiesler/BBRemotes/blob/main/apps/MonacoRemotes/README.md).

## When the software has changed

VS Code works with Git directly. To get the newest version, click the source control icon on the left (circles
connected by lines), then the three dots in the Source Control bar, then "Pull". Do this for BBRemotes too.

<center>
	<img src="../../Documentation/Common/VSCode-Git-Pull.png" width="400" />
</center>

Then build and upload again. Remember that uploading erases the droid's saved parameters.
