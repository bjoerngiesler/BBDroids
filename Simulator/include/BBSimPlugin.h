/*
  BBSimPlugin.h -- the interface between a simulated droid (a plugin: a shared library) and the programs that run
  it: Monaco Simulator (MonacoSimulator: Monaco, 3D view, real time), the batch runner (bbr_simrun) and
  anything else that loads the library -- a tuning script in Python through ctypes, for example.

  Plain C, so that any language and compiler can use it. A plugin exports one function, bbsim_plugin(), which
  returns a description of the droid and its functions. A simulation instance is self-contained: no globals, no
  clock, no threads. advance() runs as fast as the CPU allows and gives the same result every time, so a tuner
  can run many instances side by side.

  What a plugin declares:
    inputs     the droid's Monaco inputs with their default mixes, as the firmware registers them. The host
               feeds the values the receiver's mixes compute (or the keyboard's) to set_inputs().
    params     the firmware's parameters (kind FIRMWARE: names as on the droid, so a configurator and a tuner
               change the same ones), the model's physics (PHYSICS: masses, friction, motors -- what fitting the
               simulation to the real droid changes) and simulator controls (CONTROL: e.g. the drive mode).
    channels   extended telemetry, named as on the droid (BBRTelemetry.h): what a remote sees, the 3D model's
               joints follow (the model's bbr:source bindings), and a tuner records and scores.
    readouts   the simulator panel's lines (label and formatted value).
    plot       the channels the simulator plots over the last 10 s.

  Units: SI unless a parameter says otherwise. World frame: x forward at the start, z to the right; yaw positive
  to the right (clockwise seen from above).
*/
#ifndef BBSIM_PLUGIN_H
#define BBSIM_PLUGIN_H

#ifdef __cplusplus
extern "C" {
#endif

#define BBSIM_API_VERSION 1

#if defined(_WIN32)
#define BBSIM_EXPORT __declspec(dllexport)
#else
#define BBSIM_EXPORT __attribute__((visibility("default")))
#endif

/* Parameter kinds */
enum { BBSIM_FIRMWARE = 0, BBSIM_PHYSICS = 1, BBSIM_CONTROL = 2 };
/* Parameter types */
enum {
    BBSIM_FLOAT  = 0,
    BBSIM_BOOL   = 1,   /* 0 or 1 */
    BBSIM_CHOICE = 2,   /* index into `choices` ("a|b|c"); get_param may return -1: none of them ("custom") */
    BBSIM_SIGN   = 3,   /* -1 or +1 */
    BBSIM_INT    = 4
};
/* Keyboard axes of the simulator (while no remote sends). Convention: W/S A/D drive, the arrows move the head (up /
   down pitch, left / right roll), Q/E turn it. The on-screen sticks follow the keys: left stick A/D (x) and W/S (y),
   right stick the arrows (x left / right, y up / down) */
enum { BBSIM_KEY_NONE = 0, BBSIM_KEY_WS = 1, BBSIM_KEY_AD = 2, BBSIM_KEY_QE = 3,
       BBSIM_KEY_UPDOWN = 4,      /* arrow up +1, down -1 */
       BBSIM_KEY_LEFTRIGHT = 5,   /* arrow right +1, left -1 */
       BBSIM_KEY_ZX = 6,          /* X +1, Z -1 */
       BBSIM_KEY_INVERT = 0x100   /* or'ed in: the keys give the opposite sign */
};

typedef struct {
    const char* group;      /* FIRMWARE: the registry group ("drive"); PHYSICS / CONTROL: a heading */
    const char* name;       /* FIRMWARE: as on the droid; PHYSICS: the key in physics.txt; at most 17 characters */
    const char* label;      /* how the simulator labels it (NULL: the name) */
    const char* unit;       /* "" if none */
    const char* help;
    int kind;               /* BBSIM_FIRMWARE, BBSIM_PHYSICS, BBSIM_CONTROL */
    int type;               /* BBSIM_FLOAT, ... */
    double min, max, step;
    double def;             /* default (firmware: the firmware's default) */
    const char* choices;    /* BBSIM_CHOICE: "label 0|label 1|..." */
    int simulated;          /* 0: the model doesn't use it (kept so the list matches the droid's) */
} BBSimParam;

typedef struct {
    const char* name;       /* as the firmware's input */
    int axis;               /* default mix: Monaco axis ID (BBRTypes.h), 127: none */
    signed char interp[5];  /* default mix: interpolation at 0, 25, 50, 75, 100 % (BBRTypes.h Interpolator) */
    int requiresNeutral;    /* follows the remote only once its stick was centered (drive inputs) */
    int key;                /* BBSIM_KEY_*: the keyboard axis that drives it while no remote sends */
    double keyRate;         /* keyboard: how fast the value ramps towards +-1 (1/s) */
} BBSimInput;

typedef struct {
    const char* group;
    const char* name;
    int unit;               /* BBRTelemetry.h TelemetryUnit */
    float scale;            /* resolution on the wire */
} BBSimChannel;

typedef struct {
    const char* label;
    int channel;            /* index into the channels */
    double scale;           /* displayed value = channel value * scale */
} BBSimPlotSeries;

typedef struct {
    double t;               /* simulated time, s */
    double x, z;            /* position over ground, m */
    double yaw;             /* rad, positive to the right */
    double speed;           /* m/s, forward */
    /* base telemetry, as the droid sends it in the state packet */
    double telSpeed;        /* m/s */
    double telPitch, telRoll, telHeading;   /* degrees; heading 0..360 */
    int telMode;            /* Telemetry::DriveMode: 0 off, 1 velocity, 2 auto position, 3 position */
    /* for the obstacle course and the drawing */
    double mass;            /* kg, what the seesaw feels */
    double contactRadius;   /* m, cones within this distance of the contact point fall over */
    double modelHeight;     /* m, height of the 3D model's origin above the ground */
} BBSimState;

/* The ground's slope at (x, z): rise per run in x and z */
typedef void (*BBSimGradientFn)(void* ctx, double x, double z, double* gx, double* gz);

typedef struct BBSimInstance BBSimInstance;

typedef struct {
    int apiVersion;               /* BBSIM_API_VERSION */
    const char* id;               /* short, for --droid ("do") */
    const char* title;            /* "D-O" */
    const char* defaultName;      /* what remotes see by default ("DOSim") */
    const char* modelName;        /* the 3D model (apps/models/<name>), told to remotes */
    int droidType;                /* BBRTypes.h DroidType */
    const char* keyHelp;          /* "W/S drive, A/D turn, Q/E neck lean" */

    int numInputs;      const BBSimInput* inputs;
    int numParams;      const BBSimParam* params;
    int numChannels;    const BBSimChannel* channels;
    int numPlot;        const BBSimPlotSeries* plot;
    const char* plotTitle;        /* "Speed, last 10 s" */
    const char* plotUnit;         /* "mm/s" */
    double plotRange;             /* the plot shows at least +-this */
    int numReadouts;
    double cameraDistance;        /* m: the simulator's camera at the start (the droid's size) */

    BBSimInstance* (*create)(void);
    void (*destroy)(BBSimInstance* s);
    /* back to the start, standing still; parameters stay */
    void (*reset)(BBSimInstance* s);
    double (*get_param)(BBSimInstance* s, int index);
    /* takes effect at once (gains included) */
    void (*set_param)(BBSimInstance* s, int index, double value);
    /* numInputs values, as the inputs' mixes give them ([-1, 1], buttons [0, 1]); remote: 1 if a remote sends
       them, 0 if the keyboard (a droid may treat them differently, e.g. hold the head only while a remote sends) */
    void (*set_inputs)(BBSimInstance* s, const double* values, int remote);
    void (*set_drive_on)(BBSimInstance* s, int on);
    /* fn NULL: flat ground */
    void (*set_terrain)(BBSimInstance* s, BBSimGradientFn fn, void* ctx);
    /* advances by dt seconds, a multiple of 1 ms */
    void (*advance)(BBSimInstance* s, double dt);
    void (*get_state)(BBSimInstance* s, BBSimState* out);
    /* numChannels values */
    void (*read_channels)(BBSimInstance* s, double* out);
    /* readout line `index`: sets *label, writes the value into buf; 0 if there is no such line (or it's hidden) */
    int (*readout)(BBSimInstance* s, int index, const char** label, char* buf, int size);
} BBSimPlugin;

/* The one function a plugin exports */
BBSIM_EXPORT const BBSimPlugin* bbsim_plugin(void);
typedef const BBSimPlugin* (*BBSimPluginFn)(void);

#ifdef __cplusplus
}
#endif

#endif /* BBSIM_PLUGIN_H */
