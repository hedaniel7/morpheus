# Research notes

Work that bears on what Morpheus is doing: a tendon hand that grasps from
depth and servo signals, fails, works out why, practises in simulation
("dreaming") and tries again. Collected December 2026.

**How far each source is checked:** *read* means the paper or project page
itself was read; *summary* means only an abstract or search summary was seen.
Numbers marked *summary* should be checked before they are quoted.

## What this means for Morpheus

1. **Eyes for reaching, feel for grasping.** The closest published system
   reaches from vision and closes from proprioception alone, and a camera-based
   grasp policy did much worse on dynamic grasps (1). Our split (depth camera
   finds the object, servo current senses contact and slip) matches it.
2. **Learn a correction, not everything.** Residual learning on top of a base
   behaviour adapts to a new object in minutes to hours, also on real robots
   (3, 4). Our reflexes and grasp settings are that base; the dream tunes them.
3. **Dream with a model that was checked against reality.** Explore so that
   the attempt reveals the unknown parameters, identify them, then train in the
   corrected simulation (8, 9). This is wake and dream in formal terms.
4. **Remember by object, not by retraining.** Keep one skill and store what
   was learned per object or shape; retrieve it for similar objects (9, 12).
   This is what the wake-sleep profiles do.
5. **Model the tendon.** A learned motor-signal-to-tendon-force model cut the
   sim-to-real gap of a tendon finger by 41 % (7). Our servo model plays this
   role and still needs data from the real hand.
6. **Few real attempts are enough when simulation does the work.** Adapting in
   simulation and repairing with five real trials per task reached 26/30 real
   successes where baselines reached at most 3/30 (11).

## Sources

**Reflexes and developmental learning**

1. *See to Reach, Feel to Grasp* (MIT, SNU, 2026). The hand learns its grasp
   reflex from 5 steps of joint positions and the gap between commanded and
   measured position, no touch sensors; a grasp score decides when to reach and
   when to lift. Trained in MuJoCo Warp in about 4 GPU-hours. *read (by an
   external assistant)*. <https://arxiv.org/abs/2609.31323>,
   <https://blindgraspreflex.github.io>
2. Juett and Kuipers, *Learning and Acting in Peripersonal Space* (2019). A
   robot learns to reach and grasp through unguided exploration; accidental
   grasps through an innate palmar reflex bootstrap reliable grasping, which
   proved much harder than reaching. *summary*.
   <https://pmc.ncbi.nlm.nih.gov/articles/PMC6396706>

**Learning a correction on a base behaviour**

3. *RESPRECT* (RA-L 2024). Residual RL on a pre-trained multi-object policy
   learns a grasp for a new object about five times faster; shown on the real
   iCub. *read (by an external assistant)*. <https://arxiv.org/abs/2401.14858>
4. *HandelBot* (2026). A simulation base policy refined with residual RL on
   the real robot from about 30 minutes of data, 1.8x better than direct
   transfer (piano playing, not grasping). *summary*.
   <https://arxiv.org/abs/2603.12243>

**Grasping from depth**

5. *RobustDexGrasp* (CoRL 2025). A teacher with privileged state trains a
   student that sees one view's point cloud and noisy joint states; objects
   are described hand-centrically (distances from finger joints to the
   surface). *read (by an external assistant)*.
   <https://arxiv.org/abs/2504.05287>
6. *DexGraspNet 2.0* (2024). Grasps in synthetic clutter, tested with a LEAP
   hand and one top-down depth camera at 90.7 % success; depth had to be
   restored for transparent and shiny objects. *summary*.
   <https://arxiv.org/abs/2410.23004>

**Tendon hands**

7. *Sim-to-real for tendon-driven fingers* (2026). Learns tendon force from
   motor encoder signals and puts the model into simulation: 41 % smaller
   sim-to-real gap, 50 % better fingertip tracking on a real finger. *summary*.
   <https://arxiv.org/abs/2603.04351>

**Estimating unknown properties, then practising**

8. *ASID* (ICLR 2024). A policy learns to explore so that the real data best
   identifies the unknown physics; the task is then trained in the corrected
   simulation. *read (by an external assistant)*.
   <https://weirdlabuw.github.io/asid>
9. *Phys2Real* (2025/26). Physical parameters are inputs of one shared policy;
   a vision-language model guesses them, interaction refines them, weighted by
   uncertainty. *summary*. <https://arxiv.org/abs/2510.11689>
10. *PhyPush* (2026). One push estimates mass and friction, with Newton's law
    and Coulomb friction built into the learning; tested zero-shot on a real
    robot. *summary*. <https://arxiv.org/abs/2605.26284>

**Adapting with few real trials**

11. *SimEX* (2026). Adapts in simulation, then repairs with five real trials
    per task (about 10 minutes): 26/30 real successes, no baseline above 3.
    *summary*; the arXiv number looked unusual to the search tool, check it.
    <https://arxiv.org/abs/2609.38982>
12. *Success-memory test-time adaptation* (2026). Stores successful real
    trials and retrieves them to steer a frozen policy, without changing its
    weights. *summary*. <https://arxiv.org/abs/2605.10094>

**Where the idea comes from**

13. *Language Models Need Sleep* (Google Research, 2026): wake and sleep
    phases, new knowledge moved to fresh memory without overwriting, practice
    on self-made examples. <https://arxiv.org/abs/2606.03979>
14. *Generaloid* (HackLab Robotics Hackathon II winner): a frontier language
    model tuned three parameters of a hard-coded skill in 12 real attempts from
    motor telemetry. <https://github.com/iambodha/Hacklab-Robotics-Hackathon-2>
15. *Aero Hand Open* paper (2026): the hand's MuJoCo model, PPO in MuJoCo
    Playground, in-hand rotation transferred to the real hand; servo current
    is not used as an input. *read (by an external assistant)*.
    <https://arxiv.org/abs/2608.28578>
