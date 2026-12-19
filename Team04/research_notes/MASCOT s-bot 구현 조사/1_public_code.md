# 1. Public s-bot code: what exists, what does not

Investigation date: 2026-11-18/19. Every statement carries a tag.
**[VERIFIED: source, what was seen]** means a page or file was opened in this investigation.
**[UNVERIFIED: reason]** means it could not be checked. **[DERIVED]** means computed here from verified numbers.

Local copies are under
`S = /tmp/claude-1000/-home-leesg17-Github-MASCOT/1b44a4cd-37a9-4705-8034-2e4df92de79a/scratchpad/sbot_code`
(a scratch folder: a reboot or cleanup can delete it, copy what must be kept). Nothing downloaded was built, installed or run.

**Kept copies (added 11-19 by the main session):** `sources/code/` beside this report holds IDSIA-21-03 (PDF and text), the ARGoS 2 s-bot control interface (`argos2_hoelzl_6f29e91/control_interface_sbot`), the real s-bot wrapper (`argos2_mns_fork/real_robot_sbot`), Enki's `s-bot` folder, the SWARMORPH scripts, the TwoDee documents and the archived web pages. The full clones (ARGoS 2, ARGoS 3, Enki, irsim) were not kept; their URLs and commits are in section A.

---

## Bottom line

1. **Is there public s-bot code? Yes, but only fragments. No complete, runnable s-bot simulator and no released controller code is public.**
2. **What is public (all obtained and read):**
   - **Enki** (EPFL, GPL v2): a class `Enki::Sbot`, self-described as "A very simplified model of the Sbot mobile robot". A 2D cylinder on a differential drive with a 1D omnidirectional camera and simplified sound. **No gripper, no turret, no connection, no IR sensors, no traction sensor.** Present in the current repository, in the 2006 import of its history and in the 2005 release.
   - **ARGoS 2 source package of 2010-04-21** (GPL v2, GitHub copy `hoelzl/argos2`): the **s-bot control interface** (24 files, sensor and actuator API with a few constants: gripper apertures, turret speed, wheel speed, sensor counts). **Interface only: this package contains no simulated s-bot** (no entity, no physics model, no simulated sensors).
   - **ARGoS 2 fork released with Mathews et al. 2017** (GPL v2, tarball on the IRIDIA server): the **real-robot wrapper for the s-bot** (`real_robot/sbot/wrapper`, 4026 lines), which maps the ARGoS interface onto the s-bot onboard API and holds the unit conversions used on the real robot. It cannot be built: the onboard API header `sbot/sbot.h` and `libsboteye` are not included and sit in an IRIDIA SVN that needs an account.
   - **Two SWARMORPH-script listings** (plain high-level scripts, no interpreter) on IRIDIA supplementary page 2008-004.
3. **What is NOT public (evidence in section B):** **Swarmbot3D** (official 3D simulator, built on the commercial Vortex SDK, no download found on the project site, live or archived), **TwoDee** (Christensen: "let me know if you are interested in a copy"; lived in an IRIDIA SVN that needs an account), the IRIDIA common interface repository `sbotci`, `libsboteye`, the s-bot toolchain and onboard API library, and the controller code of Gross 2006, Nouyan 2009, O'Grady 2010 and SWARMORPH on s-bots. For the ARGoS 1 s-bot entity, the hardware design files and the firmware, no public copy or link was found (no page states that they are closed).
4. **How complete is the public code for an accurate model?** Not sufficient by itself. No public code models the gripper connection, the turret, the traction sensor or group transport of the s-bot.
5. **Best reference for an accurate s-bot model: not code but the public technical report IDSIA-21-03** (Pettinaro, Kwee, Gambardella, "Definition, Implementation, and Calibration of the Swarmbot3D Simulator", 2003, 82 pages, downloaded). It gives the calibrated model parameters of the official simulator (treels geometry, masses, torques, speeds, gripper force, sensor counts and ranges, validation against hardware) and reproduces the standard s-bot API header in Appendix A. The ARGoS 2 interface and the real-robot wrapper are the best **code** cross-checks for units. Section C lists every number with file and line.
6. Suggested wording for the paper (a proposal only): "No complete s-bot simulator is publicly available. We implemented the s-bot from the published specification of the project's simulator (IDSIA-21-03) and the published hardware papers, and cross-checked units against the publicly released s-bot control interface of ARGoS 2." **[DERIVED from the findings below]**

---

## A. Artifacts obtained

| # | Artifact | URL (fetched 2026-11-18/19) | Downloadable today | License, language, last activity | Local path |
|---|---|---|---|---|---|
| 1 | Enki (current) | https://github.com/enki-community/enki | Yes, cloned, HEAD `bb486bf` | GPL v2, C++, last commit 2021-10-07, repo pushed 2022-12-09 | `$S/enki` |
| 2 | Enki 1.0 and Teem 1.0 (2005) | https://lis2.epfl.ch/resources/teem/ , files under https://lis2.epfl.ch/resources/download/ | Yes, HTTP 200 for `libenki-1.0.tar.gz`, `teem-1.0.tar.gz`, `libenki-svn.tar.gz`, `teem-svn.tar.gz` | GPL, C++, archives dated 2005-10-24/25 | `$S/teem_enki_lis2005` |
| 3 | ARGoS 2 package of 2010-04-21 (copy) | https://github.com/hoelzl/argos2 | Yes, cloned, HEAD `6f29e91` | GPL-2.0, C++, last push 2011-05-18 | `$S/argos2_hoelzl` |
| 4 | ARGoS 2 fork of Mathews et al. 2017 | page https://iridia.ulb.ac.be/supp/IridiaSupp2017-008/index.html , file https://iridia.ulb.ac.be/~mathews/downloads/argos2.tar.gz (redirects to mycloud.ulb.be) | Yes, HTTP 200, 56 804 912 bytes | GPL v2 (`LICENSE.txt`), C++, tarball dated 2017-04-06 | `$S/argos2_mns_fork` |
| 5 | SWARMORPH-script listings | https://iridia.ulb.ac.be/supp/IridiaSupp2008-004/code_star_line_square.html and `code_square_arrows.html` | Yes, HTTP 200 | no license stated, script text | `$S/swarmorph_script_IridiaSupp2008-004` |
| 6 | Swarmbot3D documentation IDSIA-21-03 | record https://repository.supsi.ch/5559/ (now https://aris.supsi.ch/handle/123456789/17686 ), PDF https://aris.supsi.ch/bitstreams/00ce314a-669e-4a5d-9fcd-0b23d6285568/download | Yes, PDF, 82 pages | technical report, 2003-12-16 | `$S/swarmbot3d_docs/IDSIA-21-03.pdf` and `.txt` |
| 7 | TwoDee documentation | Christensen PhD thesis linked from https://iridia.ulb.ac.be/supp/IridiaSupp2008-012/index.html ; archived homepage and slides | Yes (documents only) | thesis 2008 | `$S/twodee_docs` |
| 8 | irsim (TwoDee descendant for the e-puck, s-bot model removed) | https://github.com/mooncos/o1-irin (student copy) | Yes, cloned, HEAD `d47e0ba` | no license, C++, 2021-04-19 | `$S/irsim_o1-irin` |
| 9 | ARGoS 3 (foot-bot, a DIFFERENT robot) | https://github.com/ilpincy/argos3 | Yes, cloned, HEAD `1d5ca33` | MIT, C++, last commit 2026-10-05 | `$S/argos3` |
| 10 | Archived IRIDIA wiki pages on the s-bot software | web.archive.org captures of 2007 and 2022, URLs in B5 and B6 | archive only | wiki pages | `$S/iridia_wiki_archive` |
| 11 | swarm-bots.org pages (live mirror and 2002 captures) | https://www.swarm-bots.org/ | Yes (static mirror, last modified 2014-06-27) | web pages | `$S/swarm-bots.org_pages` |

All rows **[VERIFIED: fetched or cloned as stated, commit hashes and HTTP codes from the commands run]**.

---

## B. S-BOT artifacts in detail

### B1. Enki s-bot model (PUBLIC, but very simplified)

- Present today: `enki/robots/s-bot/Sbot.cpp`, `Sbot.h`, `SbotObject.cpp`, `SbotObject.h`, 542 lines. **[VERIFIED: `$S/enki/enki/robots/s-bot/`, `wc -l`]**
- Self-description: `//! A very simplified model of the Sbot mobile robot. /*! Only implement a subset of the camera`. **[VERIFIED: `$S/enki/enki/robots/s-bot/Sbot.h:97-98`]**
- README lists for the S-bot only "Omnidirectional camera", "Light ring", "Simplified sound communication". **[VERIFIED: `$S/enki/README.md:19-23`]**
- Physics: 2D, flat surface ("collision and limited physics support for robots evolving on a flat surface"). **[VERIFIED: `$S/enki/README.md:4`]**
- Units of Enki: cm, g, s. **[VERIFIED: `$S/enki/doc/cookbook.dox:34-37`]**
- Parameters (quoted code):
  - `DifferentialWheeled(5, 40, 0.02),` : wheel distance 5 cm, maximum speed 40 cm/s, motor noise 2 %. **[VERIFIED: `Sbot.cpp:113`; argument order from `$S/enki/enki/robots/DifferentialWheeled.h:78`]**
  - `camera(this, 12, 64),` : omnidirectional 1D camera at height 12 cm, 2 x 64 = 128 pixels over 360 deg. **[VERIFIED: `Sbot.cpp:114`; `$S/enki/enki/interactions/CircularCam.h:151-156`]**
  - `setCylindric(6, 15, 500);` : radius 6 cm, height 15 cm, mass 500 g. **[VERIFIED: `Sbot.cpp:120`; `$S/enki/enki/PhysicalEngine.h:308`]**
  - `mic(this, 6.0, 150, MicrophonePseudoRealResponseModel, 25),` and `speaker(this, 0, 25)` : 4 microphones 6 cm from the centre, range 150 cm, 25 frequency channels. **[VERIFIED: `Sbot.cpp:142-144`; class `FourWayMic` in `Sbot.h:82-92`]**
- **No gripper, turret or IR sensor anywhere in the s-bot folder** (0 matches for grip, turret, proximity, IRSensor). **[VERIFIED: grep over `$S/enki/enki/robots/s-bot/`]**
- History: the s-bot files entered the repository on 2006-10-26 ("Copy lis branch to trunk", commit `6bc9e97`) with `mass = 500; r = 6;` and a 128-pixel `SbotCam`; the camera was renamed OmniCam on 2007-07-05 (commit `2c527cf`). No older version in the history contains a gripper. **[VERIFIED: `git log --all --diff-filter=A`, `git show 6bc9e97:libenki/enki/robots/s-bot/Sbot.cpp` lines 102-112]**
- The 2005 release `libenki-1.0` has the same model (`mass = 500; r = 6; camera(this, 64)`). **[VERIFIED: `$S/teem_enki_lis2005/x_libenki-1.0/libenki-1.0/enki/robots/s-bot/Sbot.cpp:41-51`]** Its header comment states that the Sbot camera does not reflect real hardware. **[VERIFIED: `.../libenki-1.0/enki/PhysicalEngine.h:92-95`]**
- Teem 1.0 (EPFL LIS evolutionary framework) only wraps this Enki s-bot (`EnkiSbot`, `setSpeed`, `getCamera`, ring colour, energy); its real s-bot hooks (`HAVE_SBOTAPI`, `#include <sbot/sbot.h>`) are commented out in `configure.in` and the API is not shipped. **[VERIFIED: `$S/teem_enki_lis2005/x_teem-1.0/teem-1.0/world/Enki.cpp:513-660`, `configure.in:156-180`]**
- Verdict: usable only as a sanity check of body radius and camera pixel count. Not a model of self-assembly or transport. **[DERIVED]**

### B2. ARGoS 2 s-bot control interface (PUBLIC, interface only)

- The GitHub repository `hoelzl/argos2` is described as "A copy of the ARGoS2 swarm robotics simulator developed by Carlo Pinciroli"; first commit "Initial import from the source package of 2010-04-21". **[VERIFIED: GitHub API repo record; `git log --reverse` in `$S/argos2_hoelzl`]**
- It contains `common/control_interface/sbot/` (24 files, 1962 lines) and `common/control_interface/behavioral_toolkit/sbot/ci_sbot_state.{h,cpp}`. **[VERIFIED: `find`, `wc -l`]**
- It contains **no simulated s-bot**: `simulator/space/entities/` has only e-puck, eye-bot and foot-bot entities; `simulator/sensors` and `simulator/actuators` have only `e-puck`, `eye-bot`, `foot-bot`. The s-bot sources are even commented out of the build (`common/control_interface/CMakeLists.txt:179-188`). **[VERIFIED: directory listings and that file]**
- Traces of a former simulated s-bot (ARGoS 1, the Swarmanoid simulator): "Number of leds is 8, and is defined on sbot_entity.h on simulator/swarmanoid_space/entities/" and a commented `CSBotEntity* pc_sbot = dynamic_cast<CSBotEntity*>(entities[i]);`. **[VERIFIED: `ci_sbot_leds_actuator.h:37`; `simulator/dynamic_linking/loop_functions.cpp:321-324`]** No public copy of that entity was found (GitHub code search for `CSBotEntity` and `sbot_entity` returns only these two lines). **[VERIFIED: GitHub code search, 1 hit each, both in hoelzl/argos2]** **[UNVERIFIED: whether ARGoS 1 was ever distributed outside the project; no page states it]**
- Constants and documented conventions (paths relative to `$S/argos2_hoelzl/common/control_interface/sbot/`):
  - Gripper, `ci_sbot_gripper_actuator.cpp:30-35`:
    `SBOT_GRIPPER_OPEN = 1.0; // rad`, `SBOT_GRIPPER_CLOSED = 0.0; // rad`, `SBOT_GRIPPER_OBJECT_GRIPPED = 0.30; // rad`, `SBOT_GRIPPER_OBJECT_RELEASED = 0.35; // rad`, `SBOT_GRIPPER_APERTURE_DEFAULT = 0.45; // rad`, `SBOT_GRIPPER_APERTURE_MAX_SPEED = 0.4; // rad/s`. **[VERIFIED]**
  - Gripper commands: `SetGripperAperture`, `SetGripperElevation`, `SetGripperApertureTorque` (`ci_sbot_gripper_actuator.h:85-87`); sensing: aperture, elevation, elevation torque, optical barrier (ambient, internal, external, combined), `ObjectInGripper()`, `ObjectIsGripped()` (`ci_sbot_gripper_sensor.h:75-128`). **[VERIFIED]**
  - Turret: `SBOT_TURRET_MAX_ROTATION_SPEED = M_PI/6;` (`ci_sbot_turret_actuator.cpp:30`). **[VERIFIED]**
  - Wheels: `MAX_ABSOLUTE_SPEED = M_PI*3/2; // rad/s (should approximately corresponds to 40 units on the real s-bot - to be checked!!)` (`ci_sbot_wheels_actuator.cpp:28`). **[VERIFIED]**
  - Proximity: "Sensors are numbered CCW when seen from above, from 0 to 14 starting from the rigid gripper. [0;14]" and "20 is 15 cm, 50 is 5 cm, 1000 is 1 cm, 3700 is 0.5 cm. [0;8191]" (`ci_sbot_proximity_sensor.h:50-51`). **[VERIFIED]**
  - Ground: `NUMBER_OF_GROUND_SENSORS = 4;` values 0 to 255 (`ci_sbot_ground_sensor.cpp:26-30`). **[VERIFIED]**
  - Light sensors: `NUMBER_OF_LIGHT_SENSORS = 8;` (`ci_sbot_light_sensor.cpp:29`); "located at fixed angles: (360/NUMBER_OF_LIGHT_SENSORS)*i ... counterclockwise"; "values go approx. from 1024 for 0cm to 0 for more than 250 cm, samples taken from real sbots" (`ci_sbot_light_sensor.h:39-43`). **[VERIFIED]**
  - LEDs: 8, at `(360/NUMBER_OF_LEDS)*i` counter-clockwise (`ci_sbot_leds_actuator.h:37-38`); `NUM_LEDS = 8` (`../behavioral_toolkit/sbot/ci_sbot_state.h:68`). **[VERIFIED]**
  - Traction sensor: "can read the internal forces between the tracks and the turret" (`ci_sbot_traction_sensor.h:19-20`), `GetSBotTraction(Real* x, Real* y, bool wrt_chassis = true)` (`:49`); encodings raw, angle-intensity, chassis-rotation (`ci_sbot_traction_sensor.cpp:102-133`). **[VERIFIED]**
  - Sound: binary sound sensor, `BASE_FFT_FREQUENCY = 86.1328125;` default target 1000 Hz, threshold 100, FFT log precision 9 (`ci_sbot_binary_sound_sensor.cpp:37-46, 94`). **[VERIFIED]**
  - Slope sensor: pitch and roll in degrees [-180;180] (`ci_sbot_slope_sensor.h:47-51`). **[VERIFIED]**
- Authors named in the files: Carlo Pinciroli, Vito Trianni, Eliseo Ferrante, Arne Brutschy, Alvaro Gutierrez. **[VERIFIED: `@author` lines]**

### B3. Real s-bot wrapper in the ARGoS 2 fork of Mathews et al. 2017 (PUBLIC, not buildable)

- The supplementary page "Mergeable nervous systems for robots: source code for the robot controllers" gives `wget http://iridia.ulb.ac.be/~mathews/downloads/argos2.tar.gz`. **[VERIFIED: https://iridia.ulb.ac.be/supp/IridiaSupp2017-008/index.html, live HTTP 200 and Wayback capture 2026-05-12]**
- The tarball (1706 entries) contains `argos2/real_robot/sbot/wrapper/` (35 source files) and `argos2/real_robot/sbot/setup_environment.sh`. **[VERIFIED: `$S/argos2_mns_fork/filelist.txt`]**
- It contains **no simulated s-bot** (entities: bluebot, booth, box, cylinder, e-puck, eye-bot, foot-bot, quadrotor ...) and **no s-bot control interface headers** (the wrapper refers to headers that are not in this tarball). **[VERIFIED: listings of `argos2/simulator/space/entities`, `argos2/common/control_interface`]**
- It depends on the non-public onboard API: `#include "sbot/sbot.h"` (`real_sbot.h:40`), calls in namespace `sbot_c::`, and `libsboteye` (`sboteyeLock()`); neither file is in the tarball. **[VERIFIED: `find` for `sbot.h`, `libsbot*`, `*sboteye*` returns nothing]**
- The s-bot toolchain location: `TOOLCHAIN_REP="iridia-dev.ulb.ac.be/projects/swarmanoid_toolchains/svn/sbot"`, fetched with the user's SVN account. **[VERIFIED: `$S/argos2_mns_fork/argos2/real_robot/sbot/setup_environment.sh:4, 26-30`]**
- Constants (paths relative to `$S/argos2_mns_fork/argos2/real_robot/sbot/wrapper/`):
  - `#define MAX_SBOT_SPEED_METERS 0.112`, `#define SBOT_RADIUS 0.023`, `#define MAX_DISCRETE_VALUE 40` (`real_sbot_wheels_actuator.h:50-52`); used as `convertedLSpeed = (SBOT_RADIUS * f_left_wheel_velocity) / MAX_SBOT_SPEED_METERS; leftIntSpeed = (int)(convertedLSpeed * MAX_DISCRETE_VALUE); sbot_c::setSpeed(leftIntSpeed,rightIntSpeed);` (`real_sbot_wheels_actuator.cpp:38-45`). So 40 API speed units = 0.112 m/s, wheel radius used 2.3 cm. **[VERIFIED]** 1 unit = 0.28 cm/s. **[DERIVED: 11.2/40]**
  - Turret: angle converted to degrees and clamped to +-110 before `sbot_c::setTurretRotation(n_rotation)`; same clamp for `setTurretRotationSpeed` (`real_sbot_turret_actuator.cpp:32-53`). **[VERIFIED]**
  - Proximity: `unsigned u_sensors[15]; sbot_c::getAllProximitySensors(u_sensors);` (`real_sbot_proximity_sensor.cpp:35-37`); ground: 4 readings (`real_sbot_ground_sensor.cpp:39-46`). **[VERIFIED]**
  - Traction: `sbot_c::getForce(n_x,n_y);` two readings x and y (`real_sbot_traction_sensor.cpp:28-43`). **[VERIFIED]**
  - Gripper: `sbot_c::setGripperAperture`, `setGripperElevation`, `setGripperApertureTorque` (`real_sbot_gripper_actuator.cpp:39-46`); sensors aperture, elevation, elevation torque, elevation motor torque, optical barrier (`real_sbot_gripper_sensor.cpp:39-58`); `ObjectIsGripped` and `ObjectInGripper` are "not implemented in real robot" (`:61-69`). **[VERIFIED]**
  - LEDs: colour scaled to 0..15 per channel, `sbot_c::setLightColor(unLedNumber, r, g, b, BLINKING_RATE_NO_BLINK)`, arrays of 8 (`real_sbot_leds_actuator.cpp:44-69, 115-117`). **[VERIFIED]**
  - Camera: distances from `libsboteye` pixels through a 100-entry table, one entry per cm, maximum 1 m ("default to max value - 1m"); the table is flat (2052) from 60 to 75 cm and (2173) from 91 to 100 cm (`sbot_utilities/sbot_convert_units.cpp:15-17, 97-115`); camera angular offset `fpCameraOffset = 2.844887` rad (`:135`); extra misalignment `17.5` degrees (`real_sbot_pie_camera_sensor.cpp:139`). **[VERIFIED]**

### B4. Swarmbot3D, the official 3D simulator: NOT public. Its documentation is public.

Evidence that the code is not public:
- The official simulation page describes Swarmbot3D and has **no download link**; its links are site navigation, images and the administrator's e-mail. **[VERIFIED: https://www.swarm-bots.org/index.php@main=3&sub=33.html, link list extracted]**
- The project site once had a "Download" section whose three pages said "Nothing is available for download yet." (captures 2002-05-18 and 2002-06-27); the section is absent from the navigation in the captures of 2002-08-31 and 2002-11-17. **[VERIFIED: web.archive.org/web/20020627033311/http://swarm-bots.org:80/index.php?main=4&sub=41 , .../20020518135735/...sub=42 , .../20020518200810/...sub=43 ; navigation of .../20020831173742/...main=5&sub=52 and .../20021117165915/...main=3&sub=34]**
- The site keeps a "private area". **[VERIFIED: link `private/index.html` on every page]**
- "Swarmbot3D was developed on top of Vortex, a commercial physics simulation engine from Critical Mass Lab, Inc." **[VERIFIED: same simulation page]** "it uses the Vortex SDK (for the physics) ... CVS (for the code repository)", "more than 10,000 lines of C++ code, covering more than 50 classes". **[VERIFIED: `$S/swarmbot3d_docs/IDSIA-21-03.txt:339-343`, p. 7]**
- The report says it "is complemented with the simulator software in its final version, and the Simulator User Manual", i.e. a project deliverable, with no public location given. **[VERIFIED: IDSIA-21-03.txt abstract, p. 1]**
- CORDIS lists the result "3D simulator: design and implementation of a 3D robotic simulator for swarm robotics applications" (type "Software code", partner IDSIA) with a description and no download. **[VERIFIED: https://cordis.europa.eu/result/rcn/37340?format=json , saved as `$S/swarmbot3d_docs/cordis_37340.json`]**
- Searches: GitHub repositories "swarmbot3d" 0 results; GitHub code "swarmbot3d" 8 hits, all bibliography or notes files; GitLab 0; Software Heritage origin search no match; archived personal pages of Kwee (820 URLs) and Pettinaro (24 URLs) at idsia.ch contain no simulator file. **[VERIFIED: API queries run 2026-11-18]**
- IRIDIA itself planned to "replace Vortex for 3d simulation" with an ODE-based simulator (OMiss), which also sat in an SVN that needs an IRIDIA account. **[VERIFIED: web.archive.org/web/20220528210112/https://iridia.ulb.ac.be/wiki/OMiss_-_The_ODE_based_simulator]**

What the public report documents (model): full 3D rigid-body dynamics; four reference models Fast, Simple, Medium, Detailed (2, 2, 6, 6 driving wheels; 6, 6, 8, 23 dynamic bodies); sensors IR proximity, ground IR, gripper optical barriers, encoders, force and torque, light, sound, inclinometer, omnidirectional camera; connections created and released at run time. **[VERIFIED: IDSIA-21-03.txt:2263-2280 (Table 4.4, p. 55); swarm-bots.org simulation page]** Parameters are in section C. Connection model: a rigid dynamic joint is created only "when a 'sticking-element' is in contact with a 'stick-able' object and at the same time a closing command is issued to the gripper (setGripperAperture(0))"; any non-zero aperture releases it; the detailed jaw model could not hold by contact alone "because of the large forces involved in simulation", so a dynamic joint is used there too. **[VERIFIED: IDSIA-21-03.txt:858-870, 912-915, pp. 19-21]**

### B5. TwoDee, the IRIDIA 2D simulator: NOT public

- Christensen's homepage: "I have, therefore, developed a simulator, called twodee ... Please let me know if you are interested in a copy of the twodee simulator." **[VERIFIED: web.archive.org/web/20070611220802/http://iridia.ulb.ac.be/%7Ealyhne/index.html , saved as `$S/twodee_docs/alyhne_index.html`]** The 104 archived URLs of that homepage contain no source archive. **[VERIFIED: Wayback CDX listing]**
- TwoDee was distributed inside the IRIDIA repository `sbotci`: `svn checkout svn+ssh://<your iridia username>@iridia.ulb.ac.be/usr/local/share/svn_repositories/sbotci`, then `cd sbotci/twodee; ./bootstrap.sh; ./configure; make`. **[VERIFIED: web.archive.org/web/20070223181117/http://iridia.ulb.ac.be:80/wiki/index.php/Sbot_Common_Interface , saved as `$S/iridia_wiki_archive/sci.html`]**
- Description: "a fast, specialized multi-robot simulator for the swarm-bot robotic platform ... custom rigid body physics engine, specialized to simulate only the dynamics in environments containing flat terrain, walls and holes ... approximately 85.000 lines of source code". **[VERIFIED: `$S/twodee_docs/christensen_phd_thesis.txt:819-846`]**
- Descendants: "TwoDeePuck [Bury, 2007] ... The structure and non-s-bot specific code of TwoDee was used"; "Parts of the code for TwoDee has been modified and is used in ARGoS, namely its specialized physics engine, some sensor and actuator implementations". **[VERIFIED: same file, lines 973-997]**
- A public descendant is **irsim** (course simulator for the e-puck; `configure.ac` still says `twodeepuck`; `simobject.h:3` says "super-class for almost all twodee classes"). The s-bot model itself is gone: there is `epuck.cpp`, no `sbot.cpp`; gripping code is commented out (`simulator.h:93-129`). The only s-bot number left is `double fSbotRadius = 0.06;//CSbot::TURRET_RADIUS;`. **[VERIFIED: `$S/irsim_o1-irin/irsim/configure.ac:6-7`, `simobject.h:3`, `simulator.h:93-129`, `collisions/collisionmanager.cpp:297`]**
- Searches: GitHub repositories "twodee simulator" 1 unrelated result, "twodeepuck" 0; code search `CSbot twodee` only irsim copies. **[VERIFIED: GitHub API]**
- **[UNVERIFIED: the DEA thesis TR/IRIDIA/2005-014, cited by the PhD thesis for "more details on TwoDee", was not opened]**

### B6. Other IRIDIA and EPFL software for the real s-bot: NOT public

- "libsboteye2 ... is currently located in the SVN repository of IRIDIA. Anybody that has a SSH access to the iridia server can retrieve the files." **[VERIFIED: web.archive.org/web/20070223181042/http://iridia.ulb.ac.be:80/wiki/index.php/Libsboteye , `$S/iridia_wiki_archive/libsboteye.html`]**
- "libsbotapi and toolchain also included in the 'lib' directory" of the same account-only repository. **[VERIFIED: web.archive.org/web/20070223180931/http://iridia.ulb.ac.be:80/wiki/index.php/Sbot_Common_Repository , `scr.html`]**
- The IRIDIA "new simulator" (ODE based): "You can retrieve the files from a CVS repository located on iridia server. Of course you need an account ... For anybody else interested, you should write us." **[VERIFIED: web.archive.org/web/20220706171823/https://iridia.ulb.ac.be/wiki/The_new_simulator , `new_sim.html`]**
- Onboard API: the standard s-bot API (C functions) is **printed** in IDSIA-21-03, Appendix A (pp. 65-69), e.g. `void setSpeed(int left, int right);`, `void setTurretRotation(int pos);`, `void setGripperAperture(int aperture);`, `unsigned getProximitySensor(unsigned sensor);`, `void getAllGroundSensors(unsigned sensors[4]);`, `void setLightColor(unsigned light, unsigned r, unsigned g, unsigned b, ...)`. The implementing library is not public. **[VERIFIED: IDSIA-21-03.txt:2546-2760]**
- Hardware: the EPFL pages give specifications and videos only; no CAD, PCB or firmware link. **[VERIFIED: https://www.swarm-bots.org/index.php@main=3&sub=31&conpage=sbot.html ; https://lis2.epfl.ch/CompletedResearchProjects/SwarmBots/ ; web.archive.org/web/20210918215912/http://mobots.epfl.ch/s-bot.html]** The software on board: "main control board is running LINUX, is equipped with wireless LAN"; "XScale processor board is running Familiar / GNU / Linux". **[VERIFIED: the first two pages]** **[UNVERIFIED: no statement was found that the hardware files are closed; the finding is only that no public copy or link exists on the pages opened and in the GitHub, GitLab and Software Heritage searches]**

### B7. Controller code of the published experiments: none released

- IRIDIA supplementary pages 2004 to 2010: page numbers 001 to 021 of each year 2004 to 2010 were requested live and the 61 pages that exist were scanned. The only code or archive links are optimisation instances and data. None of the s-bot pages (2006-004, 2006-007, 2007-003, 2007-004, 2007-009, 2008-002, 2008-003, 2008-004, 2008-016, 2008-017, 2008-021, 2009-006, 2009-007, 2009-010, 2009-011, 2010-002, 2010-006) links to controller or simulator code. **[VERIFIED: scan saved in `scratchpad/web/iridia/supp/`, titles and link lists printed]**
- Gross, Bonani, Mondada, Dorigo, T-RO 2006 (read in its report version TR/IRIDIA/2005-002): the only URLs are videos (IEEE Xplore multimedia, swarm-bots.org/selfassembly). No code. The paper does publish the controller numerically: Table 2 "Weights of the neural network implementing function f" (15 weights), rule parameters (0.85, 0.60, 0.85), speed levels M1 = 8, M2 = 5, M3 = 10, M4 = 20 with "A value of 20 corresponds approximately to a speed of 6.5 cm/s". **[VERIFIED: web.archive.org/web/20061010063653/http://www.swarm-bots.org/dllink.php?id=746&type=documents , text lines 698-702, 712, 826-827, 1486-1487, 1546]**
- Nouyan, Gross, Bonani, Mondada, Dorigo, TEC 2009: no code or supplementary URL in the paper (only www.swarm-bots.org and IEEE Xplore). **[VERIFIED: https://sheffield.ac.uk/media/22891/download , grep of the full text]**
- O'Grady et al., Autonomous Robots 2010 ("Self-assembly strategies in a group of autonomous mobile robots"): its page IridiaSupp2008-016 has videos and two technical reports, no code. **[VERIFIED: https://iridia.ulb.ac.be/supp/IridiaSupp2008-016/index.html]**
- SWARMORPH on s-bots: pages IridiaSupp2007-003, 2007-009 and 2008-017 have photos and videos only. Page 2008-004 ("Autonomous Reconfiguration in a Self-Assembling Multi-Robot System") publishes two SWARMORPH-script listings (primitives such as `OpenConnSlot(0)`, `SendRuleID(1)`, `SearchForConnSlot()`, `WaitSignal('back')`); the interpreter and the low-level self-assembly code are not there. **[VERIFIED: pages fetched; `$S/swarmorph_script_IridiaSupp2008-004/code_star_line_square.txt`, 124 lines]**
- Christensen fault detection: page IridiaSupp2008-012 offers the PhD thesis and a video, no code. **[VERIFIED: page fetched]**
- Gross's current lab page (University of Sheffield, Natural Robotics Lab) lists both papers with DOI links only; the publication page has 0 occurrences of "github", "source code", "software"; there is no resources page (404). **[VERIFIED: https://sheffield.ac.uk/naturalrobotics/publications and /resources]** **[UNVERIFIED: the old address naturalrobotics.group.shef.ac.uk did not answer]**

### B8. Simulators checked that contain NO s-bot model

- ARGoS 3: no path containing sbot, s-bot or s_bot in the full history (1403 commits since 2012-11-02); robot plug-ins are block, builderbot, drone, e-puck, eye-bot, foot-bot, generic, pi-puck, prototype, spiri. The ARGoS papers (IROS 2011, Swarm Intelligence 2012) contain 0 mentions of "s-bot". **[VERIFIED: treeless clone and `git log --all --name-only`; `$S/argos3/src/plugins/robots`; PDFs from https://www.argos-sim.info/stuff/ ]**
- Webots (`cyberbotics/webots`): 0 code hits for "s-bot" and "swarm-bot"; the 18 hits for "sbot" are "rosbot" files. Gazebo models (`osrf/gazebo_models`): 0. Stage (`rtv/Stage`): 0. **[VERIFIED: GitHub code search]**
- Evorobot 1.1 (Khepera) and Evorobot* (e-puck): 0 mentions of s-bot on their pages; `snolfi/evorobotpy` and `evorobotpy2`: 0 code hits. **[VERIFIED: Wayback captures 2026-10-07 and 2025-11-17 of laral.istc.cnr.it pages; GitHub code search]** **[UNVERIFIED: FARSA (SourceForge) could not be searched, SourceForge returned HTTP 403]**
- A name collision to ignore: `sbot_simulator` of SourceBots and Student Robotics is unrelated to the Swarm-bots s-bot. **[VERIFIED: web search result titles only]**
- **[UNVERIFIED: Player/Stage add-ons, NetLogo and Simbad model libraries were covered only by one web search that returned no s-bot model, not by a repository search]**

---

## C. S-bot parameters extracted (with file and line)

`R` = `$S/swarmbot3d_docs/IDSIA-21-03.txt` (page numbers of the PDF in brackets). `A2` = `$S/argos2_hoelzl/common/control_interface/sbot`. `RW` = `$S/argos2_mns_fork/argos2/real_robot/sbot/wrapper`. `EN` = `$S/enki/enki/robots/s-bot/Sbot.cpp`. All rows **[VERIFIED at the given line]** unless marked.

| Quantity | Value | Source |
|---|---|---|
| Main body diameter, height | 116 mm, 100 mm | swarm-bots.org s-bot page ("Compact size: 116 mm in diameter of the main body, 100 mm in height") |
| Diameter, total height, mass | 12 cm, 15 cm, 660 g | archived EPFL Mobots s-bot page (2021 capture) |
| Size without arms and pillar, total height, mass | cylinder 12 cm x 12 cm, 19 cm, about 700 g | Gross et al. report text lines 329-332; Nouyan 2009 text lines 277-278 |
| Body in Enki | radius 6 cm, height 15 cm, 500 g | `EN:120` |
| Turret (sim) | "max. turret diameter 5.7 cm", height 4.6 cm, COM (4, 1.1, 0) cm, MOI (1625, 3136, 1625) g cm2 | `R:705-708` (p. 17). **[UNVERIFIED: 5.7 cm is probably a radius, since the site gives 116 mm diameter]** |
| Treels: wheels | 6 (3 per side), centre wheel radius 2.2 cm, front and back 2.0 cm | `R:587-590` (p. 14) |
| Treels: geometry | back-front axle distance 8.0 cm, front wheels separation 4.2 cm, centre wheels separation 8.2 cm | `R:591-593` |
| Treels: mass, COM, MOI | 250 g, (0, -0.5, 0) cm, (338.5, 1943, 1771) | `R:594-596` |
| Wheel radius used on the real robot | 0.023 m | `RW/real_sbot_wheels_actuator.h:51` |
| Wheel distance in Enki | 5 cm | `EN:113` |
| Speed unit | 0.28 cm/s per API unit; "a speed unit correspond to 2.8 mm/s" | `R:600`, `R:642` (pp. 14-15) |
| Maximum speed | 20.0 cm/s (= 70 units); real robot "no more than 200 mm/s", software limit 90 units, "users should never use speeds higher than 70"; API range [-127;127] | `R:601`, `R:640-645` |
| Speed scale on the real robot | 40 units = 0.112 m/s | `RW/real_sbot_wheels_actuator.h:50,52` |
| Speed scale in ARGoS 2 | `M_PI*3/2` rad/s wheel speed "approximately ... 40 units" | `A2/ci_sbot_wheels_actuator.cpp:28`; with r = 0.023 m this is 0.108 m/s **[DERIVED]** |
| Speed scale in Gross 2006 | "A value of 20 corresponds approximately to a speed of 6.5 cm/s" | report text line 827. **Conflict: 0.28 cm/s per unit would give 5.6 cm/s** **[DERIVED]** |
| Maximum speed in Enki | 40 cm/s (does not match the hardware figure) | `EN:113` |
| Track motor | gear 150:1, torque unit 2.4412 mNm, maximum torque 2.1971e6 dyne cm (= 90 units) = 0.2197 Nm at the wheel axle | `R:597-599` |
| Ground friction | 12e4 dyne = 1.2 N ("set to the same value measured in reality (1.2 N)") | `R:602`, `R:2159-2160` (p. 51) |
| Turret rotation | unit 2 deg, speed 0.5 rad/s, gear 720:1, torque unit 11.7176 mNm | `R:709-713` (p. 17) |
| Turret range | text: maximum 200 deg each way, units [-100;100]; table: "[-200,200] units"; API comment: "+/- 0.75 turn. [-100;100]" | `R:745-747`, `R:711`, `R:2638`. **Conflict inside the report**; the real-robot wrapper clamps to +-110 (`RW/real_sbot_turret_actuator.cpp:33-37`) |
| Turret maximum speed in ARGoS 2 | pi/6 rad/s = 0.524 rad/s | `A2/ci_sbot_turret_actuator.cpp:30` |
| Front gripper force | "grasping force at jaw 15 N"; also "relatively high force by which the gripper is closed (15 N)" | `R:810` (p. 19); Gross et al. report lines 416-417 |
| Gripper arm | elevation torque 0.5 Nm, zero set point 15 deg, elevation range [-90;90] deg, rotation speed 0.87 rad/s | `R:811-814`, `R:885-888` |
| Gripper jaws | jaw element speed 1 rad/s; aperture per jaw [0;45] deg in the text, [0;40] in the API header | `R:813`, `R:910-911`, `R:2661` |
| Gripper constants in ARGoS 2 | open 1.0 rad, closed 0.0, gripped 0.30, released 0.35, default 0.45, maximum aperture speed 0.4 rad/s | `A2/ci_sbot_gripper_actuator.cpp:30-35` |
| Closing time | about 0.8 s for 45 deg at 1 rad/s; about 1.75 s from 1.0 rad to 0.30 rad at 0.4 rad/s | **[DERIVED from the two rows above; no source states a time]** |
| Gripper optical barrier | sensitivity 1 mm to 40 mm; reading [0;700], 0 obstructed, about 700 empty | `R:815-816`, `R:933-935` |
| Connection ring | connections accepted "on more than two thirds of its perimeter"; firm grasp is rigid and "can sustain the lifting of another s-bot" | Gross et al. report lines 412-419 |
| Connection in the official simulator | rigid dynamic joint on close command while in contact; released by any non-zero aperture | `R:861-870`, `R:912-915` |
| Flexible side arm | 5 motors, 12 joints, 11 bodies, torques 0.07 Nm horizontal, 0.04 Nm vertical, grasping force 1 N, rest position 110 deg from the front gripper axis | `R:989-995` (p. 23), `R:1022` |
| IR proximity sensors | 15, spaced 1/18 of a circle, 3 missing at the front gripper; cone about 40 deg, range about 200 mm | `R:1157-1164` (p. 26) |
| IR proximity in the simulator | 0.2 cm to 20 cm, 5 rays in a 30 deg cone, uniform noise 10 %, response y = exp(a + b log x), a = 8.44352, b = -0.777545 | `R:1217-1222` (p. 28), `R:1200-1206` |
| IR proximity reading scale | 20 at 15 cm, 50 at 5 cm, 1000 at 1 cm, 3700 at 0.5 cm, range [0;8191]; numbered counter-clockwise from the gripper | `A2/ci_sbot_proximity_sensor.h:50-51`; `R:2701-2703` |
| Ground IR sensors | 4; simulator 0.1 cm to 6 cm; real maximum sensitivity 20 to 30 mm; reading 1 at 6 mm, 25 at 2 mm, 100 at 1 mm, range [0;255] | `R:1303-1307` (p. 30), `R:1315-1316`, `R:2721-2722` |
| LED ring | 8 x 3 LEDs (8 RGB groups), intensity [0;15] per colour, 12 mCd maximum, blinking up to 10 Hz on hardware and 5 Hz in the simulator | `R:1398-1404` (p. 32), `R:1419-1420`, `R:1469-1471` |
| Light sensors | 8, reading [0;700]; ARGoS 2 samples "from 1024 for 0cm to 0 for more than 250 cm" | `R:1401-1403`, `A2/ci_sbot_light_sensor.h:39-43` |
| Omnidirectional camera | raw image 640 x 448 x 3; mirror at 11.85 cm above the turret reference; simple model: 360 deg, maximum distance 1000 cm, vertical angle 70 deg | `R:1152`, `R:1126`, `R:1134-1136` (p. 26) |
| Camera as used on the robot | maximum 15 fps, controllers ran at 4 to 9 fps; red detection reliable below 50 cm; distance table up to 1 m; "Objects up to 50 cm away can be seen reliably through the camera" | archived Libsboteye wiki page; `RW/sbot_utilities/sbot_convert_units.cpp:15-17, 97-115`; `$S/twodee_docs/christensen_phd_thesis.txt:2123` |
| Camera in Enki | 128 pixels, 1D, height 12 cm | `EN:114` |
| Microphones, speaker | report: 3 microphones 120 deg apart, 1 speaker, noise 10 %; site and EPFL page: "One speaker and four microphones"; Enki: 4 microphones | `R:1560-1561`, `R:1610-1612` (p. 37); swarm-bots.org s-bot page; `EN:142`. **Conflict 3 vs 4** |
| Traction (force) sensor | 2D force between treels and turret, `getForce(x, y)` | `A2/ci_sbot_traction_sensor.h:19-20, 49`; `RW/real_sbot_traction_sensor.cpp:31` |
| Inclinometer | pitch and roll [-180;180] deg | `R:1547-1548`; `A2/ci_sbot_slope_sensor.h:47-48` |
| Battery | 7.2 V, 1.4 Ah, 10 Wh | `R:1703`, `R:1711` (p. 39) |
| Communication | wireless LAN on the main board; no range-and-bearing device is listed for the s-bot | swarm-bots.org s-bot page (feature list read in full) |
| Mobility limits (hardware and calibrated simulation) | single s-bot topples backward at 30 deg slope; gap of 45 mm passed, 55 mm not; step up to 15 mm alone (23 mm forward), 32 mm with two connected s-bots | `R:2177-2193` (p. 52), `R:2216-2222` (p. 53), `R:2285-2287` |
| Pulling or holding force of a connection | no number in any public code or in IDSIA-21-03 beyond the 15 N jaw force and 0.2197 Nm wheel torque | **[VERIFIED: searched all obtained sources]**. 0.2197 Nm / 0.022 m is about 10 N per driven centre wheel as a motor-side bound **[DERIVED, not a measured traction]** |

---

## D. FOOT-BOT / marXbot (a DIFFERENT robot, successor of the s-bot): kept separate

The foot-bot is the marXbot-based ground robot of the Swarmanoid project ("the real marXbot (also referred to as 'foot-bot')"). **[VERIFIED: https://iridia.ulb.ac.be/supp/IridiaSupp2017-008/index.html]** None of the numbers below may be used as s-bot numbers.

- ARGoS 3 (MIT) has a complete foot-bot: entity, 2D dynamics, gripper, turret, sensors. **[VERIFIED: `$S/argos3/src/plugins/robots/foot-bot/simulator/`]**
  - `BODY_RADIUS = 0.085036758f; BODY_HEIGHT = 0.146899733f; INTERWHEEL_DISTANCE = 0.14f; WHEEL_RADIUS = 0.029112741f; PROXIMITY_SENSOR_RING_RANGE = 0.1f; OMNIDIRECTIONAL_CAMERA_ELEVATION = 0.288699733f;` **[VERIFIED: `footbot_entity.cpp:30-53`]**
  - 12 ring LEDs plus beacon, 24 proximity sensors, 12 ground sensors, range-and-bearing device, distance scanner. **[VERIFIED: `footbot_entity.cpp:128-215`]**
  - `m_fMass(1.6f)`, `FOOTBOT_MAX_FORCE = 15.f; FOOTBOT_MAX_TORQUE = 150.f;` **[VERIFIED: `dynamics2d_footbot_model.cpp:25-26, 56`]**
  - Gripper `LOCKED_NEGATIVE(-ARGOS_PI * 0.5f)`, `LOCKED_POSITIVE(ARGOS_PI * 0.5f)`, `UNLOCKED(0.0f)`. **[VERIFIED: `control_interface/ci_footbot_gripper_actuator.cpp:17-19`]**
- Enki has a marXbot: `DifferentialWheeled(15, 30, 0.02)`, `setCylindric(8.5, 12, 1000)`, rotating distance sensor. **[VERIFIED: `$S/enki/enki/robots/marxbot/Marxbot.cpp:61-66`]**
- The Mathews et al. 2017 ARGoS 2 fork contains a SWARMORPH-script implementation for the foot-bot and eye-bot (`user/nithin/controllers/bt_footbot_swarmorph_controller/`, loop functions `bt_swarmorph_lf`). This is the only public SWARMORPH implementation found, and it is for the foot-bot. **[VERIFIED: `$S/argos2_mns_fork/filelist.txt`]**
- ARGoS 2 (2010 package) simulates e-puck, eye-bot, foot-bot. **[VERIFIED: `$S/argos2_hoelzl/simulator/space/entities`]**

---

## E. Access problems and URLs that failed

- `https://iridia.ulb.ac.be/wiki/...` timed out on every attempt (curl and the fetch tool); the wiki pages were read from web.archive.org instead. `/supp/` and `/~mathews/` on the same host worked. **[VERIFIED]**
- Wayback CDX API returned "Temporarily Offline" intermittently; each listing was retried until a real listing came back. The domain-wide filter query for `idsia.ch` did not complete. **[VERIFIED]**
- `https://www.swarm-bots.org/dllink.php@id=...` (documents) returns 404 on the live static mirror; documents were taken from Wayback. **[VERIFIED]**
- `https://infoscience.epfl.ch/record/90574/files/IEEE-TRO-Gross-etal2006.pdf` returned HTTP 429; the archived report version was used. **[VERIFIED]**
- `https://zenodo.org/api/records` returned 403 and `https://sourceforge.net/directory/?q=...` returned 403; both were covered only by one web search (no s-bot result). **[UNVERIFIED: no direct search of Zenodo and SourceForge]**
- `naturalrobotics.group.shef.ac.uk` and `laral.istc.cnr.it` did not answer; the Sheffield lab was read at sheffield.ac.uk/naturalrobotics, the CNR pages from Wayback. **[VERIFIED]**
- Not opened in this investigation: Mondada et al. 2004 (Autonomous Robots), the hardware papers on infoscience.epfl.ch, project deliverables D3, D4, D5, D8 and the Swarmbot3D user manual (cited by IDSIA-21-03, no public copy found). **[UNVERIFIED]**

---

## F. Consequences for an accurate s-bot implementation

1. Take the numeric model from IDSIA-21-03 (section C), which is the calibrated specification of the project's own simulator, and state that in the paper. **[DERIVED]**
2. Resolve four conflicts before fixing parameters: speed per unit (0.28 cm/s vs 6.5 cm/s for 20 units), turret range (200 deg vs 0.75 turn vs clamp 110), jaw aperture (45 vs 40 deg), microphones (3 vs 4), and the turret "diameter 5.7 cm". The hardware papers should decide. **[DERIVED]**
3. No public code gives a connection strength or a group-transport model. These must come from the papers (15 N jaw force, rigid joint on close while in contact, traction sensor between treels and turret) and must be reported as modelling choices. **[DERIVED]**
4. The non-public code may be obtainable on request: TwoDee from A. L. Christensen (his own offer on the 2007 page), Swarmbot3D from IDSIA (needs a Vortex licence to run). **[VERIFIED: the offer text]** **[UNVERIFIED: whether either is still available]**
