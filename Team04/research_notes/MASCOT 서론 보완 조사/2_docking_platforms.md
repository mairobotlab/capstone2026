# Physically docking mobile robot platforms that the earlier survey missed (hardware prior art for Related Work)

Survey date 2026-11-18. All web pages were accessed on 2026-11-18. Scope: platforms in which mobile units physically dock and separate,
with attention to whether docking changes how much the robot can carry. The two earlier notes
(`MASCOT 세 결정별 선행연구 조사/3_team_composition_coupling.md`, `hardware_prior_art_20261103.md`) are not repeated. Works they
already cover (s-bot, Swarmanoid, O'Grady, MNS, SMORES-EP, Tri-ATHLETE, SnailBot, Singh et al., Teamformer, Pathak et al., Butler and
Fabricant, modular buses, ModQuad, marsupial teams, MobiDock, NEXT pods, Roboat, the Ford patent) appear here only where a new quote
answers one of the key questions.

Status labels (as requested):
- **VERIFIED** = the bibliography and the specific claim were both checked on a page opened this session.
- **VERIFIED-META** = the bibliography was checked (Crossref or arXiv API) and the claim comes only from the abstract (OpenAlex or arXiv).
- **UNVERIFIED** = the page with the claim could not be opened, or the claim was seen only in a search summary.

How each page was read (matters for the exactness of quotes):
- **Read as raw text by me** (downloaded, converted, searched): the DDT D1 documentation pages, the GitHub API records of the D1 manual
  repository, the PDFs of Mondada et al. 2005 (ECAL), Groß et al. 2006 (ICRA), Nouyan et al. 2009, the Swarmanoid technical report,
  Feng et al. 2024 (STORM), Kernbach et al. 2011 (arXiv 1109.2288), and all Crossref, OpenAlex and arXiv API records.
- **Read through the fetch tool** (a small model returns the quotes, so single words may deviate): New Atlas (two articles), Yanko
  Design, Designboom, the LimX news page, the Fraunhofer and KIT press pages, the TII Scheuerle page, the KUKA press page, the
  swarm-bots.org page, the Beijing Institute of Technology record page. Re-open these before a quote goes into the paper verbatim.

## 1. "D1": which robot, which company, what docking changes, who decides

### Takeaway
"D1" is the D-INFINITE (D1) modular wheel-legged robot of **Direct Drive Technology** (DDT, "DirectDrive Tech", Hong Kong per New
Atlas), not a LimX Dynamics product. One unit is a self-balancing wheeled biped, two units dock into a quadruped, and the rated load
rises from 30 kg to 80 kg (standing). Every source is company or press material, no peer-reviewed paper was found, and the official
documentation shows docking and release as operator commands on the remote controller.

### Cited Findings
- Identity and maker. The documentation site is titled "D1 Documentation", footer "© 2025, DDT · D1 Documentation", "Content updated
  2026-09-11", and links to the repository `DDTRobot/D1-Development-Manual`. The GitHub API gives the owner organisation name "Direct
  Drive Technology", repository description "DINFINITE-Development-Manual", created 2025-10-30. Source:
  [D1 Documentation](https://y1.readthedocs.io/en/latest/), [repository](https://github.com/DDTRobot/D1-Development-Manual). VERIFIED.
- Product description (official). "D-INFINITE (referred to as D1) is the world's first wheel-legged robot featuring fully modular
  whole-machine architecture. It perfectly combines the agility of wheeled robots with the adaptability of legged robots, and
  additionally supports physical fusion and separation between two robots." Source:
  [D1 Specifications, V2.3](https://y1.readthedocs.io/en/latest/pages/Specifications.html). VERIFIED (company material, not
  peer-reviewed).
- Specification table (official, single unit / docked pair). Weight with connector "24.3 kg / 48.5 kg". Degrees of freedom "8 / 16
  DOF". "Max Standing Load: Quadruped: 80 kg / Biped-wheeled: 30 kg". "Max Walking Load: Quadruped: >30 kg / Biped-wheeled: >15 kg".
  "Continuous Walking Load: Quadruped: >10 kg / Biped-wheeled: >5 kg". "Crawling Load Capacity: >100 kg". "Max Continuous Speed:
  Quadruped: 3.2 m/s / Biped-wheeled: 2 m/s". "Slope Capability: Quadruped: >35° / Biped-wheeled: >25°". "Runtime Endurance: Quadruped
  mode: ~2 h / Biped-wheeled mode: ~5 h". "Range: Quadruped: ~15 km / Biped-wheeled: ~25 km". "Flash-Dock: Available (<5 s)". "Fusion
  Communication Port: CAN-FD". "Battery Compartment: One battery per unit; two batteries for two docked units". Processor "Default:
  Jetson Orin NX 8GB". Source: [D1 Specifications, V2.3](https://y1.readthedocs.io/en/latest/pages/Specifications.html). VERIFIED.
- Who triggers docking and release (official). The remote controller menu lists "01 Quadruped Mode: Switch to quadruped mode by
  switching the system service." and "02 Unlock Bolt: Unlock the docking mechanism; switch to biped-wheeled mode first." The page has a
  section "Unlock / Fusion Switching". An error code reads "Fusion connector CAN data abnormal, possibly disconnected or cable
  damaged". Source: [D1 remote control page](https://y1.readthedocs.io/en/latest/pages/D1_remote_ctrl.html). VERIFIED. The
  documentation pages read (index, specifications, remote control) describe no autonomous rule for when to dock or split.
- Press description. New Atlas, "Modular convertible robot is one quad or two bipeds – your choice", Ben Coxworth, 2025-11-10:
  "Hong Kong robotics company Direct Drive Technology". Each biped section weighs 24.3 kg, rolls at up to 11 km/h, runs over five hours
  on a 43.2 V / 9 Ah battery. The docked quadruped weighs 48.6 kg with a maximum payload of 100 kg. A magnetic coupler lets it
  "separate into two independent biped units on demand", and the units can "join together without any hands-on human help". The setup
  "allows for both remote and autonomous control". Price US$7,499 for one biped and $13,999 for two. Applications named: security
  patrol, short-distance delivery, search and rescue, mobile filming. Source:
  [New Atlas](https://newatlas.com/robotics/d1-modular-quadruped-biped-robot). VERIFIED (press, read through the fetch tool).
- Conflict on payload. New Atlas gives 100 kg for the quadruped. The official table gives 80 kg standing load and ">100 kg" only as
  "Crawling Load Capacity". Use the official table and name the quantity (standing load).
- Autonomy claim in the press only. Yanko Design (Ida Torres, URL dated 2025-11-14): the processor "enables both remote control and
  autonomous decision-making" and "This means the D1 can figure out on its own when it needs to split apart or come together based on
  what it's facing." Also "Direct Drive Technology is calling the D1 the world's first fully modular embodied intelligence robot".
  Source: [Yanko Design](https://www.yankodesign.com/2025/11/14/this-robot-changes-shape-to-match-any-terrain-you-throw-at-it/amp/).
  This is a design blog. The official documentation does not support the statement that the robot decides by itself.
- Designboom (Matthew Burgos, 2025-11-18): the robot "can split its body into two and rejoin them again", and "the company has not yet
  released the full specifications of D1". Source:
  [Designboom](https://www.designboom.com/technology/all-terrain-modular-dog-shaped-robot-split-body-rejoin-direct-drive-technology-11-18-2025/).
  VERIFIED (press, fetch tool). The V2.3 table in the documentation is later (content updated 2026-09-11).
- LimX Dynamics is a different company. Its TRON 1 (news page dated 2024-10-17, "LimX Dynamics Launches Multi-Modal Biped Robot TRON
  1") is one biped with a "Three-In-One" modular design of three foot ends (Point-Foot, Sole, Wheeled). "TRON 1's foot-end structure
  allows for quick assembly and disassembly based on researchers' needs." The page does not mention two robots docking. Source:
  [LimX news](https://www.limxdynamics.com/zh/news/BK000040). VERIFIED (fetch tool).
- Peer-reviewed status. No paper on D1 was found. A web search for the product with "paper", "arXiv" and "IEEE" returned only press
  items and an unrelated robot (DIABLO, arXiv 2407.21500). arXiv API queries on wheel-legged docking returned no entries.

### Inferences
- In the survey's capacity terms D1 is not "zero alone". One unit already carries 30 kg (standing) and the docked pair 80 kg, a
  factor of 2.7 for standing load and of 2 for the two walking loads. Docking raises the rated load, speed and slope, and it lowers
  endurance and range. There is no load bed formed by docking.
- The two units appear to be the same product (one price per biped, one specification with "single / docked" values). Whether the
  front and rear unit differ in hardware is not stated.
- The safe wording for the decision is "operator-commanded in the documentation, autonomy claimed only in press articles".
- The paper should write "D1 (Direct Drive Technology)" in full. A different product named "D1 Pro/Edu" appeared in a search listing
  on agibot.com (page not opened), so the bare name is ambiguous.

### Gaps
- The company shop page ([shop.directdrive.com](https://shop.directdrive.com/en-ca/products/d1-robot), the source New Atlas cites)
  returned HTTP 429 on three attempts and was not read.
- Whether more than two units can dock (a Japanese headline in a search listing mentions a "centipede type") was not checked. The
  official text says "between two robots".
- No company statement was found on how the "autonomous control" mentioned by New Atlas chooses to dock or split.

## 2. Commercial and industrial platforms in which mobile units combine to carry larger or heavier loads

### Takeaway
Combining vehicles to exceed the load limit of one vehicle is established in intralogistics and heavy transport (KARIS PRO 250 kg to
one tonne with four units, LoadRunner 30 kg alone and collectives for bulky loads, SPMT modules with "infinitely scalable" payload).
None of the pages opened describes heterogeneous modules that search, and for KARIS PRO and LoadRunner the pages do not say whether
the vehicles are mechanically connected to each other.

### Cited Findings
- KARIS PRO (KIT and University of Freiburg with ten industry partners). KIT Press Release 119/2017, "On the Way to Promotion into
  the Logistics League", 2017-09-01: "Every unit can carry up to 250 kg of load." "Up to four units can combine and move a mass of one
  ton in weight together." "Several units together can move even larger goods, such as pallets." "If transport orders arrive, the
  robots decide which part of the team is suited best for the next order." "A central control is not required." "In a practical test,
  ten robots in the field interacted perfectly." Source:
  [KIT press release](https://www.kit.edu/kit/english/pi_2017_119_on-the-way-to-promotion-into-the-logistics-leagueauf-aufstiegskurs-in-der-logistik-liga.php).
  VERIFIED (press release, fetch tool). The page does not say whether combined units are physically docked or drive in formation.
- LoadRunner (Fraunhofer IML). Research News "An autonomous high-speed transporter for tomorrow's logistics", 2021-03-01: "As a
  stand-alone vehicle, the LoadRunner is able to transport and sort parcels weighing up to 30 kilograms." "Every LoadRunner can also
  haul up to four passive trailers." "These AI-driven go-carts can also work in concert as larger collectives to carry large, heavy and
  bulky objects." The swarm works through "a swarm intelligence that does not require central coordination". "The swarm system
  incorporates simulation-based artificial intelligence." Speed "up to ten meters per second". Source:
  [Fraunhofer](https://fraunhofer.de/en/press/research-news/2021/march-2021/an-autonomous-high-speed-transporter-for-tomorrows-logistics.html).
  VERIFIED (institute press page, fetch tool). New Atlas (2021-03-02) words it as two or more vehicles "carrying a load that's too
  large or heavy for one LoadRunner to manage on its own" and "towing cargo in up to four linked-together trailers". Source:
  [New Atlas](https://newatlas.com/robotics/loadrunner-warehouse-robotic-vehicle). Neither page says how vehicles are joined to each
  other. A search summary said vehicles and trailers "magnetically couple" (that page was not opened, UNVERIFIED).
- Self-propelled modular transporters (TII Scheuerle SPMT product page). "Units can be connected longitudinally, laterally, or in open
  combinations to create platforms of almost any size and shape." Load capacity "is up to a maximum of 60 tons per axle line." "This
  makes payloads with the SCHEUERLE SPMT infinitely scalable." "All functions such as steering, drive, lifting system, brakes, and
  deceleration can be controlled via joysticks." A power pack unit (PPU) is a separate element. Source:
  [TII Scheuerle](https://www.tii-group.com/tii-scheuerle/our-solutions/spmt/scheuerle-spmt). VERIFIED (company page, fetch tool).
  These are operator-driven transporters, not autonomous robots. They matter only because they block any statement that coupling
  modules to scale the payload is new.
- KUKA omniMove. KUKA press page "KUKA omniMove transports wing for A350 XWB", 2016-11-14: the vehicle "can transport a load of up to
  100 tonnes" and "two KUKA omniMoves will now be used instead of just one". Source:
  [KUKA](https://kuka.com/en-sg/company/press/news/2016/11/kuka-omnimove-at-airbus). The page does not describe coupling. A search
  summary of a brochure (not opened) stated "the mechanical coupling of two vehicles, each with a payload capacity of 45 tonnes, makes
  it possible to transport payloads weighing up to 90 tonnes or workpieces with a length of up to 30 meters". UNVERIFIED. Do not cite.
- EO smart connecting car (DFKI). Birnschein, Kirchner, Girault, Yuksel, Machowinski, "An innovative, comprehensive concept for energy
  efficient electric mobility - EO smart connecting car", 2012 IEEE International Energy Conference and Exhibition (ENERGYCON), pp.
  1028-1033, [doi:10.1109/EnergyCon.2012.6347720](https://doi.org/10.1109/EnergyCon.2012.6347720). Abstract: "a shrinkable as well as
  dockable car" with "the ability to dock with modules and other cars to form road trains". VERIFIED-META. What docking changes
  (energy, capacity) and who decides are not stated in the abstract.

### Inferences
- For Related Work the industrial line can be covered in one clause. Vehicles that work alone and combine for loads above the limit
  of one vehicle exist, with a decentralised choice of the team in KARIS PRO. In every case each vehicle carries a load alone, the
  vehicles are of one type, and the load is known from a transport order.
- KARIS PRO is the only industrial source found where the robots themselves select which units form the team. The page gives no
  method, and nothing indicates learning.

### Gaps
- No peer-reviewed paper for KARIS PRO or LoadRunner was verified (Crossref title queries returned unrelated records). Both rows rest
  on press pages.
- Physical coupling between vehicles is not confirmed for KARIS PRO, LoadRunner or omniMove.
- No patent search was made.

## 3. Academic platforms: does docking change carrying capacity, traction and mobility, or only shape?

### Takeaway
Among the academic platforms checked, docking raises the load only in two recent ones (a 2025 wheel-legged robot whose docked form
gives "high-load" locomotion, and STORM, where a load carrier gains mobility from docked locomotion modules). In the others docking
gives obstacle crossing, locomotion capability, manipulation ability, charging or shape change.

### Cited Findings
- Hybrid self-reconfigurable wheel-legged robot. Zhang, Du, Qiu, Yang, Song, "Motion Control of a Hybrid Self-Reconfigurable
  Wheel-Legged Dual-Arm Robot", 2025 IEEE/RSJ IROS, pp. 16483-16488,
  [doi:10.1109/IROS60139.2025.11246212](https://doi.org/10.1109/IROS60139.2025.11246212). Abstract: a robot "equipped with an active
  docking mechanism, enabling transitions between wheeled bipedal and multi-wheel-legged configurations". "Each module utilizes its
  manipulators for stable grasping of elevated objects and collaborative tasks, while the multi-unit system achieves efficient,
  high-load, and stable locomotion." "Experimental validation using a physical prototype". VERIFIED-META (Crossref and OpenAlex
  abstract, [institution record](https://pure.bit.edu.cn/en/publications/motion-control-of-a-hybrid-self-reconfigurable-wheel-legged-dual-/)).
  Payload numbers and who triggers docking are not in the abstract. This is the academic counterpart of D1.
- STORM. Feng, Liu, Pressgrove, Ben-Tzvi, "Autonomous Alignment and Docking Control for a Self-Reconfigurable Modular Mobile Robotic
  System", Robotics 13(5):81, 2024, [doi:10.3390/robotics13050081](https://doi.org/10.3390/robotics13050081). Full text read from the
  [VTechWorks copy](https://vtechworks.lib.vt.edu/items/cf6c0cb6-323d-499d-b9f5-d66c2fd0fb55). "The proposed robotic system mainly
  consists of two major types of robotic modules— the load carrier module and the locomotion module". "Each module is capable of
  navigating through and interacting with the environment independently." "The load carrier was designed for carrying and transporting
  packages. It incorporates four passive docking points and four cameras strategically positioned onboard to facilitate autonomous
  docking." Simulated configurations include a "triangle form to drag up the load carrier" and a "decoupled form to pass a narrow
  corridor". "A load carrier module and two locomotion modules were used in the simulations". "It is assumed that the load carrier will
  be stationary during the docking process." The real experiment validates the alignment controller with AprilTags. Motion after
  release "will be the focus of our future work". VERIFIED. This upgrades the earlier note's SNIP entry. No payload number is given.
  The paper treats how to dock, not when.
- JL-I. Zhang, Wang, Deng, Zong, Zhang, "A Novel Reconfigurable Robot for Urban Search and Rescue", International Journal of Advanced
  Robotic Systems 3(4), 2006, [doi:10.5772/5719](https://doi.org/10.5772/5719). Abstract: "The robot features a docking mechanism with
  which the modules can connect or disconnect flexibly. The active spherical joints formed by serial and parallel mechanisms endow the
  robot with the ability of changing shapes in three dimensions." "Actually all of the locomotion capabilities are pre-programmed at
  the moment." VERIFIED-META. Docking changes shape and locomotion.
- JL-2 (in the earlier note, quote added). Wang, Yu, Zhang, "JL-2: A Mobile Multi-robot System with Docking and Manipulating
  Capabilities", IJARS 7(1), 2010, [doi:10.5772/7256](https://doi.org/10.5772/7256). Abstract: every robot can perform "tasks in
  parallel, e.g. moving and grasping, but also dock with each other", and "A motorized spherical joint is formed between two docked
  robots to enhance the locomotion capability of JL-2." VERIFIED-META. Docking changes locomotion.
- AMOEBA-I. Liu, Wang, Li, Ma, Wang, Cao, "Transformation Technique Research of the Improved Link-type Shape Shifting Modular Robot",
  2006 International Conference on Mechatronics and Automation, pp. 295-300,
  [doi:10.1109/ICMA.2006.257530](https://doi.org/10.1109/ICMA.2006.257530). Abstract: "a manually reconfigurable and shape changeable
  tracked robot named "AMOEBA-1"". VERIFIED-META. Shape change only, and reconfiguration is manual, so it is not a self-docking
  platform.
- Gunryu. Hirose, Shiratsu, Fukushima (names as Crossref lists them), "A proposal for cooperative robot "Gunryu" composed of
  autonomous segments", Proc. IEEE/RSJ IROS'94, vol. 3, pp. 1532-1538,
  [doi:10.1109/IROS.1994.407651](https://doi.org/10.1109/IROS.1994.407651). Journal version: Robotics and Autonomous Systems
  17(1-2):107-118, 1996, [doi:10.1016/0921-8890(95)00066-6](https://doi.org/10.1016/0921-8890(95)00066-6). Abstract: a "group robot
  "Gunryu", each segment of which has autonomy but at the same time moves and operates cooperatively with the other segments", with
  "a primary model, GR-1, which is comprised of two prototype robot units". VERIFIED-META. What connection changes is not stated in
  the abstract.
- Souryu. Takayama, Hirose, "Development of Souryu-I connected crawler vehicle for inspection of narrow and winding space", IECON
  2000, vol. 1, pp. 143-148, [doi:10.1109/IECON.2000.973140](https://doi.org/10.1109/IECON.2000.973140). "Development of
  "Souryu-III": connected crawler vehicle for inspection inside narrow and winding spaces", IROS 2004, vol. 1, pp. 52-57,
  [doi:10.1109/IROS.2004.1389328](https://doi.org/10.1109/IROS.2004.1389328) (Crossref lists the authors as "A. Masayuki, T. Takayama,
  S. Hirose"). Abstract of the 2004 paper: "connected crawler vehicles that travel in the rubble", built "for the purpose of finding
  survivors trapped in collapsed buildings". VERIFIED-META. The abstract describes a permanently connected vehicle and mentions no
  docking or separation, so Souryu should not be cited as a docking platform.
- Super Mechano Colony (in the earlier note, quote added). Damoto, Kawakami, Hirose, Advanced Robotics 15(4):391-408, 2001,
  [doi:10.1163/156855301750398329](https://doi.org/10.1163/156855301750398329). Abstract: "a heterogeneous robotic system of
  decentralized autonomous agents with a leader agent". Test-bed: "a homogeneous colony of 12 child-machines and one mother-ship".
  "While the child-machines are grasping the stud attached around the mother-ship, each child-machine can charge its own battery".
  VERIFIED-META. Connection gives charging (and, per the earlier note, the mother body's mobility in the rover version).
- Millibot trains (in the earlier note, quote added). Brown, Vande Weghe, Bererton, Khosla, IEEE/ASME Transactions on Mechatronics
  7(4):452-461, 2002, [doi:10.1109/TMECH.2002.806226](https://doi.org/10.1109/TMECH.2002.806226). Abstract: the aim is to let small
  robots "link into a train configuration capable of crossing relatively large obstacles". Couplers "engage/disengage under computer
  control". "A manually configurable train prototype demonstrated the ability to climb standard stairs and vertical steps nearly half
  the train length." VERIFIED-META. Docking changes mobility.
- Sambot. Wei, Chen, Tan, Wang, "Sambot: A Self-Assembly Modular Robot System", IEEE/ASME Transactions on Mechatronics 16(4):745-757,
  2011, [doi:10.1109/TMECH.2010.2085009](https://doi.org/10.1109/TMECH.2010.2085009). Abstract: "Each module has its own autonomous
  mobility and can connect with other modules to form robotic structures with different manipulation abilities." VERIFIED-META.
  Docking changes shape and manipulation.
- FreeBOT. Liang, Luo, Li, Qian, Lam, "FreeBOT: A Freeform Modular Self-reconfigurable Robot with Arbitrary Connection Point - Design
  and Implementation", 2020 IEEE/RSJ IROS, pp. 6506-6513,
  [doi:10.1109/IROS45743.2020.9341129](https://doi.org/10.1109/IROS45743.2020.9341129). Abstract: "FreeBOT can move independently on
  the plane, and even climb on ferromagnetic walls; a group of FreeBOTs can traverse complex terrain." VERIFIED-META. Docking changes
  shape and terrain traversal.
- Snapbot. Kim, Alspach, Yamane, "Snapbot: A reconfigurable legged robot", 2017 IEEE/RSJ IROS, pp. 5861-5867,
  [doi:10.1109/IROS.2017.8206477](https://doi.org/10.1109/IROS.2017.8206477). Abstract: "The legs can be attached to and detached from
  the body using magnetic mechanical couplings" and the robot can "locomote in various configurations with one to six legs".
  VERIFIED-META. The legs are not independent mobile units, so this is not a docking multi-robot platform. Shape only.
- M-TRAN. Murata, Yoshida, Kamimura, Kurokawa, Tomita, Kokaji, "M-TRAN: self-reconfigurable modular robotic system", IEEE/ASME
  Transactions on Mechatronics 7(4):431-441, 2002, [doi:10.1109/TMECH.2002.806220](https://doi.org/10.1109/TMECH.2002.806220).
  Abstract: "a distributed, self-reconfigurable system composed of homogeneous robotic modules" that "can change its configuration by
  changing each module's position and connection", with software "supervised by a host computer" including "an automatic motion
  planner". VERIFIED-META. Shape and locomotion, planned.
- Autonomous modular legs. Yu, Matthews, Wang, Gu, Blackiston, Rubenstein, Kriegman, "Agile legged locomotion in reconfigurable modular
  robots", [arXiv:2505.00784](https://arxiv.org/abs/2505.00784), preprint, 2025. Abstract: "single-degree-of-freedom jointed links
  that can learn complex dynamic behaviors and may be freely attached to form multilegged machines at the meter scale". VERIFIED-META.
  The abstract does not say that modules attach themselves, and it does not treat payload.

### Inferences
- The named classical platforms fall into three groups by what connection gives. Mobility over obstacles: Millibot trains, JL-I,
  JL-2, FreeBOT. Shape or manipulation: Sambot, M-TRAN, AMOEBA-I, Snapbot. Energy: Super Mechano Colony. None of them reports a
  carrying capacity that comes from docking.
- AMOEBA-I, Snapbot and Souryu do not fit a list of robots that dock by themselves. Leave them out of the paper.
- The two academic systems that connect docking with load (Zhang et al. 2025, STORM) both keep the load on a body that also exists
  without docking. In neither is the carrying space created by the docked modules.

### Gaps
- The full texts of Zhang et al. 2025, JL-I, JL-2, Gunryu, Sambot, FreeBOT and M-TRAN were not read. Their rows rest on abstracts.
- CEBOT (heterogeneous cells, before 2000) was not verified. The Crossref query returned a different CEBOT paper.
- Japanese and Chinese language sources were not searched.
- ModQuad, the Distributed Flight Array, marsupial teams, Tri-ATHLETE and DuAxel are in the earlier notes and were not re-read.

## 4. What exactly connection gives in the s-bot line, and whether connected robots ever carry an object on themselves

### Takeaway
In the s-bot papers read, connection gives pulling force, gap crossing and step climbing, and the object stays on the ground and is
pulled or pushed. No s-bot result was found in which the object rests on the connected robots. Swarmanoid is different and must be
described fairly: the foot-bots carry a hand-bot that cannot move on the ground, and the hand-bot holds the object in its gripper
while it is transported.

### Cited Findings
- Pulling force. Mondada et al., ECAL 2005 ([doi:10.1007/11553090_29](https://doi.org/10.1007/11553090_29),
  [author PDF](https://infoscience.epfl.ch/record/97596/files/ECAL-swarmbots.pdf?version=1)), Section 2: "The goal is to pull an object
  using a swarm-bot in chain configuration". "The robots are remotely controlled by an operator." Table 1, ground 1, average pulling
  force for 1 to 5 s-bots: 2.65, 6.75, 11.4, 15.1, 18.5 N. "The large performance step between one and two s-bots is generated by a
  physical stabilization of the pulling structure." VERIFIED.
- Gap and step. Same paper. Gap passing: "In this experiment the robots are assembled by hand and controlled by a simple program
  performing hole detection and robot lifting to compensate structure bending. Depending on the gap size, this is a strictly
  collaborative task with a threshold performance." Table 2 gap size for 1 to 5 s-bots: 4, 9, 18, 22, 22 cm. Table 3 step size:
  1.5, 4.5, 10, 14, 16 cm. Table 1 also gives the average collective speedup 1, 1.4, 1.36, 1.27, 1.29 for 1 to 5 s-bots. "Each s-bot can lift, with its gripper, only one other
  s-bot." VERIFIED.
- Transport is pulling or pushing. Groß et al., ICRA 2006
  ([doi:10.1109/ROBOT.2006.1642087](https://doi.org/10.1109/ROBOT.2006.1642087), [author PDF](https://sheffield.ac.uk/media/23029/download)):
  "The object has a weight of 813 g. It has to be transported by pulling/pushing it towards a target (i.e., a light source)." "The task
  is such that it cannot be solved by a 1-module robot alone." VERIFIED.
- Nouyan et al., IEEE TEC 2009 ([doi:10.1109/TEVC.2008.2011746](https://doi.org/10.1109/TEVC.2008.2011746),
  [author PDF](https://sheffield.ac.uk/media/22891/download)): the robots "self-assemble into physically connected pulling
  structures". Group transport is "the cooperative pushing and pulling of the prey toward the nest". "The prey weighs 800 g and
  requires the cooperative effort of two or more s-bots to be moved." The s-bot arm has "one DOF for elevating the arm to which the
  gripper is attached (e.g., to lift another s-bot)". VERIFIED.
- The one place where the word "carried" occurs. Swarm-bots project page: "they are all attached to an s-toy that has to be carried",
  caption "4 s-bots connected to an s-toy are coordinately transporting it." The page does not say that the object leaves the ground.
  Source: [swarm-bots.org](https://swarm-bots.org/index.php@main=3&sub=35&conpage=s21r.html). VERIFIED (fetch tool).
- Swarmanoid carries a robot that holds the object. Technical report of Dorigo et al. 2013
  ([doi:10.1109/MRA.2013.2252996](https://doi.org/10.1109/MRA.2013.2252996),
  [TR/IRIDIA/2011-014](https://iridia.ulb.ac.be/IridiaTrSeries/link/IridiaTr2011-014.pdf)). Figure 1 caption: "The hand-bot has no
  autonomous mobility on the ground, and must be carried by foot-bots to the location where it can climb and grasp interesting
  objects." Robot description: foot-bots are "capable of self-assembling and of transporting either objects or other robots". "For the
  swarmanoid to transport an object, the hand-bot can grasp the object while itself being transported by the foot-bots." "The gripper
  can also rotate with a load of 2 N (e.g., the weight of a book)." The demonstration used "an environment containing a single shelf
  and book". VERIFIED (technical report text, which may differ in wording from the magazine version).

### Inferences
- A fair sentence is "connected s-bots pull or push an object along the ground". The sentence "s-bot style robots only pull" is not
  safe for the whole lineage, because in Swarmanoid the composite carries the object off the ground, held by the hand-bot.
- The difference from the paper's system that the sources support is narrower and still clear. In Swarmanoid the load is held by the
  gripper of one robot type (2 N), the text does not state that the load grows with the number of connected foot-bots, and what the
  foot-bots add is ground mobility for the hand-bot. In the paper's system the load rests on a bed that exists only between docked
  modules, and the number of docked modules sets the box length that fits.
- For s-bots the gain is a force threshold (two or more robots for an 800 g prey) and mobility (gap, step). For the paper's system
  the gain is a geometric capacity that no single module has.

### Gaps
- Mondada et al. 2004 (Autonomous Robots) and the full text of Mondada et al. 2005 (IEEE RAM,
  [doi:10.1109/MRA.2005.1458313](https://doi.org/10.1109/MRA.2005.1458313), abstract only) were not read. The statement "no s-bot
  result with an object resting on the robots" covers the four sources above and one web search, not the whole literature.
- The published magazine text of Swarmanoid was not compared with the technical report.

## 5. Heterogeneous docking modules: which systems dock different module types, and what each type contributes

### Takeaway
Docking between different module types is not new. SYMBRION and REPLICATOR dock three robot types (Backbone for actuation, Scout for
exploration, Active Wheel for transport of other robots), STORM docks locomotion modules to a load carrier, and the earlier notes
already hold Swarmanoid, the Super Mechano Colony and RIMRES. In none of them is a load-carrying space created by the docking of
different types.

### Cited Findings
- SYMBRION and REPLICATOR. Kernbach, Schlachter, Humza, Liedke, Popesku, Russo, Ranzani, Manfredi, Stefanini, Matthias, Schwarzer,
  Girault, Alschbach, Meister, Scholz, "Heterogeneity for Increasing Performance and Reliability of Self-Reconfigurable Multi-Robot
  Organisms", IROS 2011 workshop on "Reconfigurable Modular Robotics", San Francisco, 2011 (arXiv journal reference),
  [arXiv:1109.2288](https://arxiv.org/abs/1109.2288). Full text read. VERIFIED (workshop paper, arXiv copy).
  - Backbone: "specialized in strong 3D locomotion and actuation capabilities in the organism mode. The robot possesses a strong
    brushless drive capable of lifting several robots."
  - Scout: "specialized in fast locomotion on challenging terrains for exploration tasks. Therefore, the platform is equipped with
    additional sensors compared to the other platforms in order to scan the surroundings and the floor." "In any case, the Scout robot
    is able to lift two other modules."
  - Active Wheel: "a fully functional platform, specialized in transportation tasks. It was designed to carry and transport an
    organism consisting of several Scout or Backbone robots in a most energy-efficient way. The robot is able to approach the
    requested module/organism" and dock to it.
  - Common docking: "A key element of heterogeneous robot platforms is the ability to dock mechanically and electrically to merge into
    a larger artificial multi-cellular organism." The docking unit is called CoBoLD. Docked robots share energy through "an organism's
    power sharing bus".
  - The words "payload" and "carry an object" do not occur in the text (checked by search). What is carried is other robots.
  - Who decides when to dock or split is not stated in this paper.
- Companion record. Kernbach et al., "Multi-Robot Organisms: State of the Art", ICRA 2010 workshop "Modular Robots: State of the Art",
  pp. 1-10 (arXiv journal reference), [arXiv:1108.5543](https://arxiv.org/abs/1108.5543). VERIFIED-META (not read).
- STORM (Section 3): two module types. The load carrier holds packages and has passive docking points and cameras. The locomotion
  module has tracked and wheeled modes and the active docking mechanism. VERIFIED.
- Super Mechano Colony (Section 3): child machines and a mother-ship, charging while connected. VERIFIED-META.
- D1 and the industrial vehicles of Section 2 use units of one type.

### Inferences
- SYMBRION and REPLICATOR are the closest match to "three heterogeneous module types, each able to move alone, one type for
  exploration and one for transport". The paper cannot say that three complementary module types are new. It can say what each type
  contributes in its own system and that the contribution there is locomotion, sensing and the transport of other robots.
- In every heterogeneous system found, the type that carries (Active Wheel, load carrier, hand-bot gripper) carries by itself. The
  paper's distinguishing fact is that no module type carries alone and the capacity exists only in the docked combination.

### Gaps
- The SYMBRION and REPLICATOR project produced many papers. Only one was read. A paper in which an organism transports an external
  object, or one that states the docking decision mechanism, may exist and was not searched for by author.
- The number of robots built per type and any payload figure for the Active Wheel were not found in the paper read.

## 6. Who decides when to dock and when to split in the platforms found, and is any of these decisions learned

### Takeaway
No source read in this session reports a learned decision of when to dock or split. The decision is an operator command (D1 in the
official documentation, SPMT), pre-programmed (JL-I), a decentralised team choice without a stated method (KARIS PRO), or not stated.

### Cited Findings
- D1: operator menu items "Quadruped Mode" and "Unlock Bolt" ([remote control page](https://y1.readthedocs.io/en/latest/pages/D1_remote_ctrl.html)).
  Press claims of autonomy only ([New Atlas](https://newatlas.com/robotics/d1-modular-quadruped-biped-robot),
  [Yanko Design](https://www.yankodesign.com/2025/11/14/this-robot-changes-shape-to-match-any-terrain-you-throw-at-it/amp/)).
- KARIS PRO: "the robots decide which part of the team is suited best for the next order" and "A central control is not required"
  ([KIT press release](https://www.kit.edu/kit/english/pi_2017_119_on-the-way-to-promotion-into-the-logistics-leagueauf-aufstiegskurs-in-der-logistik-liga.php)).
- LoadRunner: "a swarm intelligence that does not require central coordination" and "simulation-based artificial intelligence"
  ([Fraunhofer](https://fraunhofer.de/en/press/research-news/2021/march-2021/an-autonomous-high-speed-transporter-for-tomorrows-logistics.html)).
  The page does not say what the artificial intelligence decides.
- SPMT: joystick operation ([TII Scheuerle](https://www.tii-group.com/tii-scheuerle/our-solutions/spmt/scheuerle-spmt)).
- JL-I: "all of the locomotion capabilities are pre-programmed at the moment" ([doi:10.5772/5719](https://doi.org/10.5772/5719)).
- STORM: the paper controls the docking approach. The load carrier is assumed stationary. When to dock is not treated
  ([doi:10.3390/robotics13050081](https://doi.org/10.3390/robotics13050081)).
- M-TRAN: "an automatic motion planner" and a "user interface to design appropriate configurations", supervised by a host computer
  ([doi:10.1109/TMECH.2002.806220](https://doi.org/10.1109/TMECH.2002.806220)).
- ECAL 2005 s-bot measurements: "The robots are remotely controlled by an operator" ([doi:10.1007/11553090_29](https://doi.org/10.1007/11553090_29)).
- SYMBRION and REPLICATOR (paper read), Zhang et al. 2025, Gunryu, Sambot, FreeBOT, the EO car: not stated in what was read.

### Inferences
- The finding of the earlier survey holds for the new platforms. The paper can state that in the docking platforms it cites, the
  sources describe operator-commanded, pre-programmed or rule-based docking, or do not state the mechanism, and that none reports a
  learned decision. Keep "to our knowledge".
- The LoadRunner wording ("simulation-based artificial intelligence") is the only place where learning might hide. It concerns the
  swarm system in general on the page read. Do not write that LoadRunner's coupling is rule-based. Write that the source does not
  describe the decision.

### Gaps
- For platforms verified from abstracts only, the decision mechanism may be described in the full text.

## 7. Is there a platform that searches as separate units, docks to gain carrying capacity for objects found during the search, and has heterogeneous modules

### Takeaway
No such platform was found. No direct threat to the positioning appeared in this session. The three properties occur separately or in
pairs, and the closest combination remains Swarmanoid from the earlier survey, followed by SYMBRION and REPLICATOR.

### Cited Findings
- Two extended web searches with different wording (heterogeneous modules that explore separately and then dock to carry an object too
  large for one module, and modules that search individually and dock into a load bed whose capacity depends on the number of docked
  modules) returned SYMBRION and REPLICATOR ([arXiv:1109.2288](https://arxiv.org/abs/1109.2288)), the SMORES-EP system
  ([arXiv:1709.05435](https://arxiv.org/abs/1709.05435), in the earlier notes), the Millibots mapping team, RIMRES (in the earlier
  notes) and docking-control papers. None combines the three properties.
- Property by property, from the sources verified above:
  - Search as separate units: Scout robots of SYMBRION and REPLICATOR are "specialized ... for exploration tasks". KARIS PRO, LoadRunner
    and D1 receive orders or operator commands and do not search.
  - Docking that adds carrying capacity: D1 (30 kg to 80 kg standing load), KARIS PRO (250 kg per unit, one tonne with four), Zhang et
    al. 2025 ("high-load"), SPMT. All use one unit type and each unit carries alone.
  - Heterogeneous docking modules: SYMBRION and REPLICATOR (three types), STORM (two types). The load is other robots or sits on the
    carrier module alone.

### Inferences
- The conjunction in the paper (every module drives and senses alone, no module carries alone, docked modules of different types
  form the load bed, the number of docked modules sets the box length, the objects are found during the search) is not matched by any
  source found in this session or in the two earlier surveys.
- The single properties are all taken. The paper must claim the conjunction, not a part.

### Gaps
- This is a negative result from web search, three API sources and citation reading. Patents, theses and non-English literature were
  not searched. The arXiv API returned no entries for several multi-term docking queries, so recent preprints are covered by web search
  only.
- "Reviewer-safe" wording needs "to our knowledge".

## 8. Catalogue table (one row per platform, same axes)

### Takeaway
Seventeen platforms on nine axes. Rows marked "earlier note" are already in the earlier surveys and are listed only because the
assignment named them and a new quote was added.

### Cited Findings

| Platform | Year | Type | Module types | What docking changes | Payload single vs docked | Who decides docking | Evidence | Citation | Status |
|---|---|---|---|---|---|---|---|---|---|
| D1 / D-INFINITE (Direct Drive Technology) | 2025 | Commercial | One unit type (two wheeled bipeds dock into a quadruped) | Payload, speed, slope (endurance and range fall) | Standing 30 kg vs 80 kg. Walking >15 kg vs >30 kg. Continuous walking >5 kg vs >10 kg | Operator (remote menu) in the documentation. Autonomy only claimed in press | Hardware product | [DDT D1 Specifications V2.3](https://y1.readthedocs.io/en/latest/pages/Specifications.html), [remote control](https://y1.readthedocs.io/en/latest/pages/D1_remote_ctrl.html), [New Atlas 2025-11-10](https://newatlas.com/robotics/d1-modular-quadruped-biped-robot) | VERIFIED (company and press, not peer-reviewed) |
| Hybrid self-reconfigurable wheel-legged dual-arm robot | 2025 | Academic | Not stated (wheeled biped modules with arms) | Configuration, "high-load, and stable locomotion" | Not stated in abstract | Not stated in abstract | Hardware prototype | Zhang, Du, Qiu, Yang, Song, IROS 2025, pp. 16483-16488, [doi](https://doi.org/10.1109/IROS60139.2025.11246212) | VERIFIED-META |
| STORM | 2024 | Academic | Heterogeneous, 2 types (load carrier, locomotion module) | Mobility of the carrier over terrain. Load sits on the carrier alone | Not stated | Docking approach autonomous. When to dock not treated | Hardware (docking alignment), simulation (configurations) | Feng, Liu, Pressgrove, Ben-Tzvi, Robotics 13(5):81, 2024, [doi](https://doi.org/10.3390/robotics13050081) | VERIFIED |
| SYMBRION / REPLICATOR | 2011 | Academic | Heterogeneous, 3 types (Backbone, Scout, Active Wheel) | 3D locomotion and actuation, sensing, power sharing, transport of other robots | Not stated (Scout "able to lift two other modules") | Not stated | Hardware prototypes | Kernbach et al., IROS 2011 workshop, [arXiv:1109.2288](https://arxiv.org/abs/1109.2288) | VERIFIED (workshop paper) |
| KARIS PRO | 2017 | Research and industry project | One unit type | Payload (team of units) | 250 kg per unit vs one tonne with up to four units | Decentralised ("the robots decide which part of the team is suited best") | Hardware (ten robots) | [KIT Press Release 119/2017](https://www.kit.edu/kit/english/pi_2017_119_on-the-way-to-promotion-into-the-logistics-leagueauf-aufstiegskurs-in-der-logistik-liga.php) | VERIFIED for loads (press). Physical coupling UNVERIFIED |
| LoadRunner (Fraunhofer IML) | 2021 | Research prototype, licensed to industry per a search summary (not opened) | One vehicle type plus passive trailers | Payload and size of load (collectives), towing | 30 kg alone. Collectives "carry large, heavy and bulky objects" (no number) | "swarm intelligence that does not require central coordination" | Hardware | [Fraunhofer Research News 2021-03-01](https://fraunhofer.de/en/press/research-news/2021/march-2021/an-autonomous-high-speed-transporter-for-tomorrows-logistics.html) | VERIFIED for loads (press). Physical coupling UNVERIFIED |
| SPMT (TII Scheuerle) | Product page undated | Commercial, industrial | Axle-line modules plus power pack unit | Payload and platform size | Up to 60 t per axle line, "infinitely scalable" | Operator (joysticks) | Hardware product | [TII Scheuerle SPMT](https://www.tii-group.com/tii-scheuerle/our-solutions/spmt/scheuerle-spmt) | VERIFIED (company page) |
| KUKA omniMove | 2016 | Commercial, industrial | One vehicle type | Claimed payload and length | Up to 100 t single (page). 45 t + 45 t = 90 t coupled only in a search summary | Not stated | Hardware product | [KUKA press 2016-11-14](https://kuka.com/en-sg/company/press/news/2016/11/kuka-omnimove-at-airbus) | Coupling UNVERIFIED |
| EO smart connecting car | 2012 | Academic prototype | Cars plus attachable modules | Road trains (effect not stated) | Not stated | Not stated | Hardware prototype car | Birnschein et al., ENERGYCON 2012, pp. 1028-1033, [doi](https://doi.org/10.1109/EnergyCon.2012.6347720) | VERIFIED-META |
| JL-I | 2006 | Academic | Homogeneous (per abstract, modules) | Shape in three dimensions, locomotion | None | Pre-programmed | Hardware | Zhang, Wang, Deng, Zong, Zhang, IJARS 3(4), 2006, [doi](https://doi.org/10.5772/5719) | VERIFIED-META |
| JL-2 (earlier note) | 2010 | Academic | Homogeneous | Locomotion capability | None | Not stated | Hardware | Wang, Yu, Zhang, IJARS 7(1), 2010, [doi](https://doi.org/10.5772/7256) | VERIFIED-META |
| Millibot trains (earlier note) | 2002 | Academic | Train modules | Mobility over obstacles and stairs | None | Couplers "under computer control". Prototype manually configured | Hardware prototype | Brown, Vande Weghe, Bererton, Khosla, IEEE/ASME T-Mech 7(4):452-461, 2002, [doi](https://doi.org/10.1109/TMECH.2002.806226) | VERIFIED-META |
| Gunryu | 1994 | Academic | Autonomous segments (two prototype units) | Not stated in abstract | None | Not stated | Hardware (GR-1) | Hirose, Shiratsu, Fukushima, IROS'94, pp. 1532-1538, [doi](https://doi.org/10.1109/IROS.1994.407651) | VERIFIED-META |
| Super Mechano Colony (earlier note) | 2001 | Academic | Heterogeneous concept (mother-ship, child machines) | Charging while connected | None | Not stated | Hardware test-bed (12 + 1) | Damoto, Kawakami, Hirose, Advanced Robotics 15(4):391-408, 2001, [doi](https://doi.org/10.1163/156855301750398329) | VERIFIED-META |
| Sambot | 2011 | Academic | Homogeneous | Shape, manipulation ability | None | Not stated | Hardware | Wei, Chen, Tan, Wang, IEEE/ASME T-Mech 16(4):745-757, 2011, [doi](https://doi.org/10.1109/TMECH.2010.2085009) | VERIFIED-META |
| FreeBOT | 2020 | Academic | Homogeneous | Shape, terrain traversal | None | Not stated | Hardware | Liang, Luo, Li, Qian, Lam, IROS 2020, pp. 6506-6513, [doi](https://doi.org/10.1109/IROS45743.2020.9341129) | VERIFIED-META |
| M-TRAN | 2002 | Academic | Homogeneous | Shape, locomotion | None | Planned (motion planner, host computer) | Hardware (ten modules) | Murata et al., IEEE/ASME T-Mech 7(4):431-441, 2002, [doi](https://doi.org/10.1109/TMECH.2002.806220) | VERIFIED-META |

Checked and excluded as docking platforms: AMOEBA-I ("manually reconfigurable", [doi](https://doi.org/10.1109/ICMA.2006.257530)),
Snapbot (legs snap onto a body, [doi](https://doi.org/10.1109/IROS.2017.8206477)), Souryu (permanently connected crawler vehicle,
[doi](https://doi.org/10.1109/IROS.2004.1389328)), LimX TRON 1 (one biped with exchangeable foot ends,
[LimX news](https://www.limxdynamics.com/zh/news/BK000040)), autonomous modular legs ([arXiv:2505.00784](https://arxiv.org/abs/2505.00784),
self-attachment not stated). All VERIFIED-META except TRON 1 (VERIFIED on the company page).

### Inferences
- Read down the "what docking changes" column: payload appears in four rows (D1, Zhang et al. 2025, KARIS PRO, LoadRunner) plus the
  SPMT, always with one unit type and always with a unit that carries alone.
- Read down the "who decides" column: no entry says learned.

### Gaps
- Years for the two industrial product pages are the dates of the pages cited, not the product launch dates.

## 9. Closest platforms, phrases the paper must not use, and candidate sentences

### Takeaway
The paper's position survives as a conjunction. The closest new platforms each lack at least two of its properties. Several single
claims are blocked and are listed below with the blocking source.

### Cited Findings
(1) The closest platforms found in this session and what each lacks

- **D1 (Direct Drive Technology, 2025, VERIFIED, company material).** Has: units that drive alone and dock, a rated load that rises
  from 30 kg to 80 kg, a commercial product. Lacks: different module types, a single unit that cannot carry, a load bed formed by
  docking, a search task, a documented autonomous decision (operator menu in the documentation), any peer-reviewed evaluation.
- **SYMBRION / REPLICATOR (2011, VERIFIED, workshop paper).** Has: three module types that each move alone and share one docking
  unit, a type for exploration (Scout) and a type for transport (Active Wheel). Lacks: external objects as cargo (it carries other
  robots), a capacity that arises from docking, a stated decision mechanism, a find and deliver task in the paper read.
- **STORM (2024, VERIFIED).** Has: two module types that each navigate alone, a load carrier for packages, autonomous docking control
  on hardware. Lacks: a capacity that depends on docking (the carrier holds the packages alone), a search task, a decision of when
  to dock, hardware results for the docked configurations (simulation only).
- **KARIS PRO (2017, VERIFIED for loads, press) and LoadRunner (2021, VERIFIED for loads, press).** Have: units that work alone and
  combine for loads above the limit of one unit, a decentralised choice of the team (KARIS PRO). Lack: different module types,
  a unit that cannot carry alone, a search for unknown objects, confirmed physical docking between vehicles, a peer-reviewed source.
- From the earlier survey, **Swarmanoid** stays the closest overall (unknown environment, three robot types, the object held off the
  ground). With the quotes of Section 4 its gap is now exact: the hand-bot cannot move on the ground, the load is 2 N in one
  gripper, and the decision is a fixed behaviour sequence.

(2) Phrases the paper must NOT use, with the blocking source

1. "D1 by LimX Dynamics" or any attribution of D1 to LimX. D1 is made by Direct Drive Technology. TRON 1 of LimX does not dock.
2. "The first robots in which docking increases the payload" or "docking for payload is new". Blocked by D1 (30 kg to 80 kg), KARIS
   PRO (250 kg to one tonne), LoadRunner, Zhang et al. 2025 ("high-load"), the SPMT.
3. "No commercial platform docks to carry more." Blocked by D1.
4. "The first heterogeneous docking modules" or "the first system with three module types". Blocked by SYMBRION and REPLICATOR
   (three types), STORM (two types), and by Swarmanoid and the Super Mechano Colony in the earlier notes.
5. "Unlike prior modular robots, every module is autonomous and moves alone." Blocked by SYMBRION and REPLICATOR, STORM ("Each module
   is capable of navigating through and interacting with the environment independently"), Sambot, JL-2, D1.
6. "Connected swarm robots only pull" or "s-bot style systems cannot carry". Blocked by Swarmanoid ("must be carried by foot-bots",
   "the hand-bot can grasp the object while itself being transported by the foot-bots"). Say "pull or push along the ground" for
   s-bots only.
7. "D1 decides by itself when to split." Only press articles say so. The documentation shows operator commands.
8. "World's first modular ..." in any form. The D1 documentation itself uses "world's first wheel-legged robot featuring fully
   modular whole-machine architecture", and the claim cannot be compared.
9. "Existing docking platforms are all teleoperated." Blocked by KARIS PRO (the robots choose the team) and by the engineered
   autonomous systems of the earlier survey. Say that no source reports a learned decision.
10. "Superadditive" or "more than the sum" for D1 without numbers. If used, give the quantities: standing load 30 kg and 80 kg
    (factor 2.7), walking load factor 2.
11. Any payload number for LoadRunner collectives, omniMove tandems or coupled KARIS units beyond the quotes above. They are not
    verified.

(3) Candidate sentences for the Related Work paragraph on physically docking robots (no em dash, colon or semicolon)

1. "Physical connection between mobile robots has mostly served traction and mobility. Connected s-bots pull or push an object
   along the ground with a force that grows with the number of robots, and they cross gaps and steps that stop a single robot
   [Mondada 2005, Groß 2006, Nouyan 2009]."
2. "In Swarmanoid, foot-bots carry a hand-bot that cannot move on the ground, and the hand-bot holds the retrieved object in its
   gripper while it is transported [Dorigo 2013]."
3. "Docking that raises the load a robot can carry appears in recent wheel-legged platforms, in which two self-balancing units dock
   into one four-legged body with a higher rated load [D1 documentation, Zhang 2025], and in intralogistics vehicles that combine
   to move loads beyond the limit of one vehicle [KARIS PRO, LoadRunner]."
4. "Docking between different module types exists as well. SYMBRION and REPLICATOR combine three robot types for actuation,
   exploration and the transport of other robots [Kernbach 2011], and STORM docks locomotion modules to a load carrier [Feng 2024]."
5. "In these platforms a single unit or a dedicated carrier module already holds the load, and docking adds mobility or a higher
   rated load. To our knowledge none of the cited sources reports a learned decision of when to dock or split. In our system no
   single module can carry a box, the load bed exists only between docked modules of different types, and the number of docked
   modules sets the length of the box that fits."

Notes on the sentences. Sentence 3 cites company and press material for D1, KARIS PRO and LoadRunner. Mark these as product
documentation or press releases in the reference list. In sentence 3 "a higher rated load" is supported by numbers only for D1. For
Zhang 2025 the abstract says "high-load" for the multi-unit system. If the venue prefers peer-reviewed sources only, keep Zhang 2025
and cite D1 in a footnote. Sentence 5, first sentence, holds for the load-carrying platforms named in sentences 2 to 4: the hand-bot
gripper (Swarmanoid, docking adds ground mobility), one D1 unit (30 kg, docking adds rated load), one KARIS PRO or LoadRunner
vehicle (250 kg, 30 kg), the Active Wheel and the STORM load carrier (docking adds mobility). For Zhang 2025 the abstract does not
say what a single unit carries, so check the full text before sentence 5 is applied to it. The third sentence of 5 describes the
paper's own system and must match the manuscript's numbers.

### Inferences
- The paragraph can be honest and still sharp if it grants three things first (connection for traction, docking for payload, docking
  of different types) and then states the conjunction that none of them has.
- The author's two criticisms are both right in substance. The draft missed D1 class platforms, and the s-bot line is mainly about
  pulling. The correction needed is the attribution of D1 and the fair treatment of Swarmanoid.

### Gaps
- Sentences 3 and 4 rest partly on abstracts (Zhang 2025) and press pages (KARIS PRO, LoadRunner). Read the full text of Zhang et
  al. 2025 before submission and replace the press pages with peer-reviewed sources if such sources exist.
- The fetch-tool quotes (list at the top) should be re-opened before any of them is printed verbatim.
