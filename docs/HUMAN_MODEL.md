# The human body model behind Biomechanics

`RagdollSettings.Biomechanics` (humanoid profiles only) adds a model of the passive human body to the humanoid rig. This page says, joint group by joint group, what is
modelled and where each number comes from. The markings are those of the source comments: **from memory** means the
value was written down without the original at hand, **not verified** that it was not checked against the original
text, **guess** or **estimate** that no measured value stands behind it. Nothing here has been fitted to measurements
of falls.

All of it acts in joint space, as constraints between a joint's two bodies, or as contact materials. The passive
moments act inside the solver: each step a curve is linearised where the joint is (`PassiveTissue.Linearise`) and
applied as a spring with the curve's local stiffness, damped by the tissue's viscosity, so it shares the solve with
gravity, the contacts and the joints. (The one exception is the viscosity of the shank's axial rotation, an implicit
impulse; see [the knee](#the-knee).) Nothing pushes against the world and nothing assigns a pose.

The ranges of motion and the segment masses are the skeleton profile's (the host's data). Where the profile has no
range, the library uses the defaults named below.

## Contents

- [Common to every joint](#common-to-every-joint)
- [Legs: hip, knee, ankle](#legs-hip-knee-ankle)
- [The knee](#the-knee)
- [Shoulder, arm and forearm](#shoulder-arm-and-forearm)
- [The elbow](#the-elbow)
- [Spine, neck and head](#spine-neck-and-head)
- [Residual muscle tone](#residual-muscle-tone)
- [Protective reaction of a conscious body](#protective-reaction-of-a-conscious-body)
- [Grips](#grips)
- [Contacts](#contacts)
- [Not modelled](#not-modelled)
- [References](#references)
- [About the clips](#about-the-clips)

## Common to every joint

**Joint frames.** Each joint's anatomical axes (forward, up, side) are the skeleton's model axes in the reference
(bind) pose, carried by the parent bone. They do not depend on how the body lies when physics starts. (This part is
not specific to Biomechanics.)

**The hand-off pose.** An animation may pose a joint past its anatomical range. Such a limit is opened to the start
pose plus a margin of 0.05 rad (about 3 degrees), and under Biomechanics it closes again only as the joint itself
comes back: opened' = min(opened, current + margin). It never opens again and never pushes the joint
(`PassiveTissue.TightenUpper`, `BioKneeGeometry.Ratchet`, `ShoulderRhythm.Ratchet`, and the spine's ratchet in
`Ragdoll.Torso.cs`).

**End-of-range resistance** (`PassiveTissue.EndRange`). Zero up to the angle the reference pose has (the relaxed one),
then M = W (e(angle) − e(slack)) / (1 − e(slack)) with e(x) = exp(rate (x − limit)), reaching W at the limit. W is the
gravity moment of the limb below the joint. The rate is the hip flexion exponent of Riener and Edrich (1999),
0.0750 per degree, taken for the ball joints that paper did not measure. Past the limit the hard limit is the wall
(or, where there is none, the moment goes on rising with its slope at the limit, `PassiveTissue.Wall`).

**Gravity moment.** Several quantities below are expressed in the gravity moment G of what a joint carries: the mass
beyond the joint times g times the distance from the joint to that mass's centre, measured on the ragdoll. A smaller
or lighter body gets proportionally weaker tissue, so it moves the same way.

## Legs: hip, knee, ankle

Source: `Rig/PassiveLegMoments.cs`, `Ragdoll/Ragdoll.PassiveJoints.cs`.

| What | Model | Numbers and where they come from |
| --- | --- | --- |
| Passive elastic moments of hip, knee and ankle | Each joint's moment is a sum of exponentials of its own angle and of its neighbours' angles (Riener and Edrich 1999), applied in the solver as a spring per joint coordinate, linearised where the joint is. The cross terms are the two-joint muscles: hamstrings and rectus femoris across hip and knee, gastrocnemius across knee and ankle. | The paper's "generic subject". Of the coefficients, only the hip's 1.4655, 1.3403, 8.072 and 0.0750 were matched against excerpts of the paper; **the rest were not checked against the original text**. Their signs were checked for consistency with the anatomy, and the curves for the expected behaviour (tests/PassiveLegMoments): the three moments balance at about 37° hip flexion, 16° knee flexion and 15° plantarflexion; a straight leg raised to 90° has about −51 N·m at the hip and +47 N·m flexing the knee. A straight knee has about +10 N·m of flexion moment: a property of the fit, not of the code. |
| Range the curves are used on | Outside it a joint's moment stays at its value at the border; the hard limit is the wall. | The profile's ranges; without them hip 120° flexion / 30° extension, ankle 20° dorsiflexion / 50° plantarflexion (AAOS normal values, Greene and Heckman 1994, **from memory**); knee −5° to 145° (the knee's default range). |
| Scaling to the character | Moments scale with leg mass times leg length against a reference leg. | Winter (2009), table 4.1: thigh + leg + foot 0.161 of body mass, hip to ankle 0.245 + 0.246 of body height; for a 75 kg, 1.75 m adult (**assumed**; the paper's subjects' size was not available). |
| Viscosity | A viscous moment on each leg joint. | Relaxed knee from the pendulum test: 0.014 N·s/(rad·m⁴) normalised by height⁵ (Valle et al. 2006), 0.23 N·m·s/rad at 1.75 m. Taken for hip and ankle too (**a guess of the order only**). |
| Hysteresis | The joint's dry friction (its joint motor's torque budget) is raised to hold a static elastic moment. | 0.1 of the joint's largest passive moment in its range: **a guess** (no measured value was at hand; Esteki and Mansour 1996 report the dissipative part as velocity-dependent, for a finger joint). |
| Hip axial rotation | End-range resistance, and a hard stop about the femur at the same range, measured from the reference pose at any flexion (`AddHipRotationStop`); a bound opened for the hand-off pose closes as a ratchet. The stop's stiffness is sized as the knee's stops (below). | The profile's range; without it 45° internal and external (AAOS, Greene and Heckman 1994, **from memory**). The moment at the bound is the leg's gravity moment. |

## The knee

Source: `Rig/BioKneeGeometry.cs`, `Ragdoll/Ragdoll.BioKnee.cs`.

A rig may split the shank into a short segment under the knee and the long shin. Under Biomechanics that is one
anatomical knee with one angle: both hinges turn about one axis, the reference pose's knee axis (perpendicular to the
thigh and to the backward fold, not the cross product of thigh and shin, which an A-pose would turn towards the front).
The bounds act directly between the thigh and the long shin; the short segment only keeps from bending backwards past
the hyperextension bound. The passive moment inside the range is the leg model above.

| What | Numbers and where they come from |
| --- | --- |
| Range | The profile's two knee hinges' flexion caps added up and the larger hyperextension; else −5° to 145°. |
| Stop stiffness | Sized so that the body's weight at 0.1 m from the knee deflects a stop by 3°; capped at half the solver's substep rate. Design values, no source given. |
| Sideways play of the shank | 2° either side: **a guess** within the few degrees of varus / valgus laxity of an extended knee. |
| Stop damping | Critical. |

**Axial rotation of the shank** (screw-home). The long shin turns about its own axis on the thigh, measured from the
reference pose at the knee's present flexion. The range is nearly nil with the knee straight and opens with flexion,
external rotation more than internal. It is a hard stop that, as the knee extends and the range narrows, follows only
as far as the shank has come back (it never pushes); the passive tissue's wall at the range turns the shank back, and
its pull on the knee angle (the range depends on it) makes the pair one potential. Both act in the solver: the wall as
a spring about the shank's axis, set each step from its curve where the shank is, and the pull as a moment about the
knee axis. The viscosity acts as an implicit impulse on the shank's axial motion before the solve, so it only ever
takes speed out and does not resist the stop's own correction.

| What | Numbers and where they come from |
| --- | --- |
| Range at 90° of flexion and beyond | 22° external, 15° internal (37° in all, 59 % external), within what these report: unloaded cadaver knees, about 5° of obligatory rotation in the first 10° of flexion, then little to 45°, about 20° by 110° ("Tibiofemoral movement 1", *J Bone Joint Surg Br* 2000, PMID 11132285; authors Iwaki, Pinskerova and Freeman **from memory**); knee-healthy subjects under 6 and 9 N·m at 30°, 60° and 90°: external rotation 56–60 % of the total (Lund University study, lup.lub.lu.se/record/2967321), with Shoemaker and Markolf (1982) measuring more rotation at 90° than at 20° under 10 N·m (**from memory**, via that study); 100 normal knees under anaesthesia: external rotation 15–70° at 90° of flexion, about 9° more than at 30° (abstract only, orthobullets.com/evidence/1985992). |
| Range with the knee straight | 3° each way: **a guess** ("nearly nil", the lock's laxity). |
| Shape | Linear in flexion between 0° and 90°, constant past 90°: **a guess**. |
| Moment at the bound | 6 N·m for a 75 kg body at the full range, scaled with the body's mass: the lower end of the 6 to 10 N·m the laxity studies read the range at. Below the full range in proportion to the range (**a guess**). |
| Viscosity | The relaxed knee's from the pendulum test (Valle et al. 2006), measured in flexion and taken for the axial rotation too: **a guess of the order**. |

## Shoulder, arm and forearm

Source: `Rig/ShoulderRhythm.cs`, `Ragdoll/Ragdoll.Shoulder.cs`, `Ragdoll/Ragdoll.PassiveJoints.cs` (biceps).

| What | Model | Numbers and where they come from |
| --- | --- | --- |
| Reach | The upper arm's direction is measured on the thorax: its elevation from the chest's down and its plane of elevation. The largest elevation in each plane is an envelope through the clinical limits, linear between them. Passive tissue resists progressively towards the envelope's edge (zero up to where the reference pose has the arm) and past it as a wall that keeps rising; the moment at the edge is the arm's gravity moment. The clavicle's directional caps stay as the hard backstop. | The profile's flexion, extension, abduction and adduction; without them 170 / 60 / 170 / 40° (AAOS, Greene and Heckman 1994, **from memory**: 180 / 60 / 180 / 40, flexion and abduction taken at 170). Horizontal adduction 135° and horizontal abduction 45° (same source, **from memory**; the profile has neither). |
| Axial rotation of the upper arm | The profile's range, narrowing as the arm nears the edge of its envelope, held by the same kind of wall. The narrowing's pull on the arm's direction is applied too, so the pair is the gradient of one potential. | Wang et al. 1998: total axial range from 157° down to 94° on average depending on the position in the shoulder's cone (the abstract; the surfaces themselves were not at hand). Scaled from 1 at the centre to 94/157 at the edge; the linear shape in between is **a guess**. Default range ±90° (AAOS, **from memory**). |
| Shoulder girdle | The clavicle stands for the girdle (the rig has no scapula). It follows the arm through an elastic coupling between chest, clavicle and upper arm whose moment is bounded by the arm's gravity moment: a pulled arm lifts the shoulder first, then drags the thorax; a load on the shoulder beyond the arm's weight folds it in. | Scapulohumeral rhythm about 2:1 after a setting phase of 30° (Inman, Saunders and Abbott 1944, **from memory**; later three-dimensional work finds about 2.3:1): the clavicle turns by a third of the elevation past 30°. Protraction and retraction by a third of the arm's forward or backward reach: the same ratio, **a guess**. At most 30° of clavicle elevation (Inman et al. 1944, **from memory**), and within the clavicle's own cone (default 0.35 rad). The coupling reaches the arm's gravity moment at a deviation of the clavicle's whole cone: **a guess**. |
| Forearm | Pronation and supination: the forearm's twist on the upper arm from the reference pose, held by the same wall at the profile's axial range of the elbow, with a hard stop about the forearm at that range (see [the elbow](#the-elbow)); the moment at the bound is the forearm and hand's gravity moment, so a held, twisted hand turns the forearm before the upper arm. The wrist has no axial freedom. | Default ±80° (AAOS, **from memory**). |
| Biceps, long head | A tendon path over shoulder and elbow, stretched by shoulder extension with a straight elbow: force = k · max(0, stretch)². | Moment arms about 2 cm at the elbow near full extension (Murray, Delp and Buchanan 1995) and about 2 cm for shoulder flexion (Ackland et al. 2008), **from memory, to be checked against the source**; only their ratio enters. The stiffness is set so that at the end of shoulder extension with the elbow straight the tendon holds the forearm and hand against their own weight. |
| Viscosity | Arm and forearm. | The leg's value (Valle et al. 2006) scaled by the gravity moment of the limb below the joint against the leg's: **a guess of the order only**. |

## The elbow

Source: `Ragdoll/Ragdoll.Joints.cs` (`AddBioElbow`, `TryAddForearmTwist`).

The elbow is built as the knee is. Its flexion is the angle about the reference pose's elbow axis as the upper arm
carries it (perpendicular to the upper arm and to the forward fold), and the forearm's lean off that plane stays at
the reference pose's carrying angle. All four are bounds on the forearm's direction, so the flexion bounds read the
in-plane angle alone, whatever the lean; there is no hinge constraint. A start pose outside a bound is admitted and the
bound closes as a ratchet as the forearm comes back.

| What | Numbers and where they come from |
| --- | --- |
| Range | The profile's elbow; else −5° to 145°. |
| Carrying angle | The reference forearm's lean off the elbow's plane, with the knee's sideways play (2°) either side. |
| Stop stiffness | As the knee's: the body's weight at 0.1 m held to 3° (the load of a body held by the wrist with the elbow bent), capped at half the solver's substep rate. |
| Pronation and supination | A hard stop about the forearm, measured from the reference pose, over the profile's axial range of the elbow; else 80° each way. Same stiffness. |

## Spine, neck and head

Source: `Rig/SpinalResistance.cs`, `Ragdoll/Ragdoll.Torso.cs`.

The spine has five joints from the pelvis to the head. Each resists bending forward, backward, to either side and
twisting either way, each direction with its own curve: a neutral zone without resistance, then

M(u) = EndMoment · (exp(B u) − 1) / (exp(B) − 1), u = (angle − slack) / (range − slack),

reaching EndMoment at the end of the range and rising further (linear from 1.5 ranges on). The joints of a region are
springs in series, so under one moment every joint is at the same fraction of its range. A second curve on each whole
region (pelvis to chest, chest to head) starts at the region's end of range: the end stop of the rib cage and the
ligaments. In the solver each direction is a one-sided soft limit, linearised every step where the joint is.

**How the range is shared.** Every motion segment goes to the nearest of the five joints, by a fixed table: from the
pelvis to the skull base, the lower, mid and upper spine joints are taken to sit at 27 %, 50 % and 76 % of the span
(the hand-tuned humanoid's bone heights; a real spine has T12–L1 at 31 % and C7–T1 at 79 %), whatever the
skeleton's own heights. A spine with fewer simulated bones hands a missing joint's range to the next one up.

| Joint | Segments |
| --- | --- |
| pelvis to lower spine | L3–S1 |
| lower to mid spine | T10–L3 |
| mid spine to chest | T5–T10 (and the rib cage) |
| chest to neck | T1–T5 and C4–T1 |
| neck to head | C0–C4 (including the atlanto-axial joint, half of all neck rotation) |

So the lumbar joints take most of the bending and little twist, the thoracic joint most of the trunk's twist.

| What | Numbers and where they come from |
| --- | --- |
| Per-segment ranges (how a region's range is shared) | White and Panjabi (1990), "representative" angles per motion segment. The thoracic and L1–L2 flexion-extension values were checked against secondary sources (T1–T5 4°, T6–T7 5°, T7–T9 6°, T10 9°, T11–T12 12°; L1–L2 12°); the cervical, lumbar, lateral and axial values are **from memory**. In vitro segment ranges overstate what a whole body does, so the table only says how a region's range is shared. |
| Flexion share of flexion + extension | Lumbar 0.75 (Pearcy 1984, L1–S1 about 52° flexion to 16° extension, **from memory**); thoracic 0.6, cervical 0.5, upper cervical 0.4: **guesses** following the clinical totals. |
| Region totals | The clinical normal range (AAOS, **from memory**): trunk flexion 80°, extension 25°, lateral bend 35°, rotation 45°; neck 45°, 45°, 45°, 60°. |
| Neutral zone | A fifth of a joint's range (Panjabi 1992, **from memory**). |
| Growth B | From the passive stiffness of the lumbar torso by quarter of its range (McGill, Seguin and Bennett 1994, as tabulated in a 2022 meta-analysis of trunk passive stiffness): flexion 0.36 → 2.78 N·m/° (×7.7), lateral bend 0.45 → 4.79 (×10.6), axial 0.17 → 1.33 (×7.8); for an exponential the ratio of the last to the first quarter is exp(0.75 B), so B = 2.7, 3.2, 2.7. Extension was not tabulated: taken as flexion. Neck: B = 3. |
| Trunk end moments (in gravity moments G of the upper body) | Flexion 1.34 G: in the flexion-relaxation phenomenon (Floyd and Silver 1955; McGill and Kippers 1994: the back muscles fall silent at about 80–90 % of full lumbar flexion, **from memory**) the passive tissues alone carry the upper body, so the flexion moment is one G at 0.9 of the range. Extension 0.31 G, lateral 0.57 G, axial 0.21 G, from the quarter stiffnesses above over the ranges those subjects reached (about 40°, 25° and 30°; Lee and McGill report 36° of flexion at full moment; the others **from memory**), extension taken as half of flexion (**a guess**). For a 70 kg adult G is about 96 N·m (half the body mass at 0.28 m: **an estimate**). |
| Neck end moments | 1.5 G flexion, 1.0 G extension and lateral, 0.8 G axial, with G about 5.6 N·m for a 70 kg adult (5.7 kg at 0.1 m): **guesses** inside McGill, Jones, Bennett and Bishop (1994), who found tolerable passive neck moments under 10 N·m, more in flexion than in extension or lateral bend. |
| Region end stop | Reaches the end moment once more over a quarter of the range past the region's end: **a guess**. |
| Damping | 0.3 of critical beyond the neutral zone (**a guess**: passive tissue is lightly damped, so a head keeps swinging after the trunk stops). Neck viscosity over the whole range 1.5 N·m·s/rad for a 70 kg adult, scaled by G: the order of the joint damping head-neck multibody models use, **from memory, not verified; treat it as a guess**. |
| Hard walls | At 1.2 times the joint's largest range, where the passive curves have long turned steep (**a guess**: passive ranges exceed the active clinical ones by some 10–20 %, **from memory**). |

## Residual muscle tone

Source: `Rig/MuscleTone.cs`, `Ragdoll/Ragdoll.FallResponse.cs`.

Each joint (hips, knees, shoulders, elbows, the spine, neck and head) resists leaving the pose it had when physics
took over:

τ = a(t) · clamp(k (q − q_handoff) + d q̇, ±f G), a(t) = exp(−t / T), t = seconds since the activation (the death).

The torque only resists: it pulls towards the hand-off pose and never past it, and the stiffness only decays. The
time before the hand-off counts, so a late hand-off finds the muscles already slack: below an activation of 0.001
the tone stops.

| What | Numbers and where they come from |
| --- | --- |
| Time constants T | Muscle deactivation about 40 ms (Zajac 1989 / Winters 1990, the defaults OpenSim quotes) to 50 ms (young) and 60 ms (old adults) in Thelen 2003. Legs 40 ms, trunk and arms 50 ms, neck and head 60 ms: which region gets which end of that range is the design's order, **not a measurement**. |
| Stiffness k | 0.91 G: intrinsic ankle stiffness as a fraction of the load stiffness in quiet standing, 0.91 ± 0.23 (Loram and Lakie 2002). Below 1, so tone alone cannot hold a standing body up. Used for every joint: **an extrapolation from the ankle**. |
| Damping d | Critical damping of k on the joint's effective inertia. |
| Torque bound f | 1 G: residual tone can carry the limb's weight, not lift more. |

## Protective reaction of a conscious body

Source: `Ragdoll/Ragdoll.FallResponse.cs`. Only when the host says the character is still conscious when physics
takes over (knocked down, not killed); off for deaths and by default. The switch is not part of the public API.

From an upright body only, for at most 0.65 s, the arms reach towards the side the body is falling to. The direction
is the extrapolated centre of mass x + v / ω₀, ω₀ = √(g / l) (Hof et al. 2005), against the middle of the feet. The
reaction stops under a grab, in water, while the standing hold runs, or once the chest is low; an arm stops being
driven as its hand meets the floor, so the elbow can yield. **The thresholds and the reach strength are not from a
measurement.** There is no stepping.

## Grips

Source: `Rig/GripMechanics.cs`, `Ragdoll/Ragdoll.BioGrab.cs`. How to grab: [USAGE.md, Grabs](USAGE.md#grabs).

| What | Model | Numbers and where they come from |
| --- | --- | --- |
| Force budget | One grabber exerts one bounded total force (the strongest grip's); the grips share it by what each needs. | A grip at 0.95 of its cap counts as saturated and asks for 0.5 more; every grip keeps at least 0.2 of an equal share; the shares follow the demand with a 50 ms time constant (of the order of a muscle's activation time, Zajac 1989, **from memory**). All **guesses**. |
| Reel | The pull from where the bone lay to the hand never asks the body for more acceleration than the budget can give after carrying its weight. | At least 1 m/s² (**a guess**). |
| Reach | Two targets further apart, or closer, than the chain of bones between the two grips allows are pulled back onto what the chain can reach: [max(0, 2 · longest − total), total] for rigid links joined by ball joints. | Targets kept within 0.97 of the chain's full length (**a guess**). |
| Coupling | Each grip is a spring-damper sized on the mass it drives (its share of the body), not on the one light body it holds, bounded by its share of the budget, so a blocked body lags behind the hand. The grip is a point: the body turns freely about it. | 4 Hz on the driven mass, so a body hangs at most 1.6 cm below a still hand and follows hand motion up to a few hertz (voluntary arm motion stays below about 5 Hz, **from memory**): **a guess**. Critically damped (virtual coupling, Colgate, Stanley and Brown 1995, **from memory**). |
| Slip | A grip saturated for a while slides along its bone towards the pull, within the bone. | After 0.15 s, at 0.3 m/s: **guesses**. |
| Release | The hand opens gradually, so the stretch the joints carried does not spring back as a jump. | 0.1 s, of the order of a voluntary finger extension (**from memory**): **a guess**. |

## Contacts

Source: `Ragdoll/Ragdoll.BioContacts.cs`, `Rig/BodyContactTissue.cs`. Materials by body part, for the ragdoll's own
bodies only; contacts with anything else keep their materials.

**Self contact.** Where two parts of the body touch, the tissue between them gives as a Hertz contact, stiffening with
depth, up to the depth of the two layers; then bone meets bone (the firm default spring). Soft regions are relaxed
muscle under fat (belly, chest, thigh, calf, upper arm, buttocks); bony ones are skin over bone (head, elbow, knee, the
front of the shin, hands, feet).

| What | Numbers and where they come from |
| --- | --- |
| Soft tissue modulus | 25 kPa, a middle value of about 10–50 kPa for relaxed muscle and fat in vivo (**from memory**: indentation studies of the thigh and buttock for pressure-ulcer models, e.g. Linder-Ganz et al. 2007, *J Biomech* 40:1443; Then et al. 2007). |
| Skin over bone | 150 kPa: **a guess** inside skin indentation moduli of 0.1–0.5 MPa over bony sites (**from memory**). |
| Poisson's ratio | 0.49, nearly incompressible (**from memory**: 0.45–0.49 in the same models). |
| Layer depth before bone | Belly, pelvis, thigh 2.5 cm; calf 2 cm; chest, upper arm 1.5 cm; forearm, neck 1 cm; skin over bone 4 mm (**a guess**). The soft ones are **guesses** for the order: about a third to a half of the muscle and fat over the bone. The bony ends of a soft limb (elbow, olecranon, knee, ankle) and the front of the shin (half-angle 60°) count as bony; their extents are **guesses**. |
| Stiffness | F = K d^1.5, K = 4/3 E* √R, 1/E* = (1 − ν²)/E₁ + (1 − ν²)/E₂ (Hertz 1882; the elastic part of Hunt and Crossley 1975, *J Appl Mech* 42:440; both **from memory**). |
| Dissipation | Hunt–Crossley c = 1.5 s/m, a middle value of the 1–2 s/m in OpenSim's gait models' foot contacts (HuntCrossleyForce, Sherman, Seth and Delp; **from memory**); at least the damping of a restitution of about 0.3 (**a guess** for the order: limbs do not bounce off the body). |

**Ground.** The ground keeps its firm contact spring. The friction of each part falls from static to kinetic with the
slip speed at its contact points, μ(v) = μk + (μs − μk) exp(−(v / v₀)²) (the Stribeck form without its viscous term,
e.g. Andersson, Söderberg and Björklund 2007, *Tribol Int* 40:580, **from memory**). A part resting on the ground
resists rolling by the moment its contact patch can carry, and a part touching at a single point resists turning on
the spot; like static friction this takes out at most the turn there is and never pushes.

| What | Static / kinetic | Where it comes from |
| --- | --- | --- |
| Clothing (trunk, pelvis, thighs, upper arms) | 0.6 / 0.45 | Textile on concrete or wood about 0.4–0.7 static (**a guess** from the order of textile friction data); a clothed body sliding on a road about 0.4–0.8 kinetic, from pedestrian throw reconstructions (**from memory**). |
| Knee and shin | 1.0 / 1.0 | A kneeling body rests most of its weight on the bony front of the knee and the shin's edge, which press into the ground through a thin layer and grip it. No drop with slip speed (**a guess**: no data found for this contact). With 0.8 or less the knees of a kneeling body slide forward and it sits back onto its heels; with 0.9 or more they hold (simulated). |
| Bare skin (hands, forearms, neck) | 0.8 / 0.6 | Skin on dry rough surfaces about 0.4–1 (**from memory**: Derler and Gerhardt 2012, *Tribol Lett* 45:1, review). |
| Head (hair over the scalp) | 0.5 / 0.35 | **A guess**. |
| Shoe soles | 0.9 / 0.7 | Static about 0.6–1 on a dry floor (**from memory**: Chang et al. 2001, *Ergonomics* 44:1217, slip-resistance review). |
| Stribeck slip speed v₀ | 0.03 m/s | **A guess**: soft materials show it at millimetres to centimetres per second. |
| Contact patch | a = √(R d) | Hertz (**from memory**). |
| Rolling resistance | up to 0.5 N a | A moment of N a needs all the pressure at the patch's edge; half of that (**a guess**: a soft patch's pressure does not gather at its edge). |
| Turning on the spot | up to 3π/16 μ N a | A circular Hertz patch (Johnson 1985, *Contact Mechanics*, **from memory**). |

## Not modelled

- Active muscle control after death: the tone above only fades.
- Stepping or balance: the protective reaction reaches with the arms only, and only for a conscious body.
- A scapula: the clavicle stands for the shoulder girdle.
- Axial rotation of the wrist.

## References

As the source comments cite them; where a comment gives no title or journal, none is added here. Entries the tables
mark **from memory** were not checked against the original.

- Ackland et al. (2008). *J Anat* 213:383. Moment arm of the biceps for shoulder flexion (from memory).
- AAOS normal values: Greene and Heckman (1994) (from memory).
- Andersson, Söderberg and Björklund (2007). *Tribol Int* 40:580. Stribeck friction (from memory).
- Chang et al. (2001). *Ergonomics* 44:1217. Slip resistance of shoe soles (from memory).
- Colgate, Stanley and Brown (1995). Virtual coupling for haptic display (from memory).
- Derler and Gerhardt (2012). *Tribol Lett* 45:1. Skin friction, review (from memory).
- Esteki and Mansour (1996). Dissipative part of a finger joint's passive moment.
- Floyd and Silver (1955); McGill and Kippers (1994). Flexion-relaxation (from memory).
- Hertz (1882). Contact of elastic bodies (from memory).
- Hof et al. (2005). Extrapolated centre of mass.
- Hunt and Crossley (1975). *J Appl Mech* 42:440. Contact dissipation (from memory).
- Inman, Saunders and Abbott (1944). *J Bone Joint Surg* 26:1. Scapulohumeral rhythm (from memory).
- Johnson (1985). *Contact Mechanics*. Spin moment of a Hertz patch (from memory).
- Linder-Ganz et al. (2007). *J Biomech* 40:1443; Then et al. (2007). Soft tissue moduli (from memory).
- Lee and McGill. Lumbar flexion at the full moment.
- Lund University study, lup.lub.lu.se/record/2967321. Axial laxity of the knee at 30°, 60° and 90°.
- Loram and Lakie (2002). *J Physiol* 545:1041. Ankle stiffness in quiet standing.
- McGill, Jones, Bennett and Bishop (1994). *Clin Biomech* 9:193. Passive moments of the neck.
- McGill, Seguin and Bennett (1994). *Spine* 19:696. Passive stiffness of the lumbar torso, as tabulated in a 2022
  meta-analysis of trunk passive stiffness (PMC9293810).
- Murray, Delp and Buchanan (1995). *J Biomech* 28:513. Moment arm of the biceps at the elbow (from memory).
- Orthobullets evidence 1985992 (abstract only). Axial laxity of 100 normal knees under anaesthesia.
- Panjabi (1992). Neutral zone (from memory).
- Pearcy (1984). Lumbar flexion and extension (from memory).
- Sherman, Seth and Delp. OpenSim HuntCrossleyForce (from memory).
- Shoemaker and Markolf (1982). Axial rotation of the knee under 10 N·m (from memory, via the Lund study).
- Riener R, Edrich T (1999). Identification of passive elastic joint moments in the lower extremities. *J Biomech*
  32:539–544.
- "Tibiofemoral movement 1" (2000). *J Bone Joint Surg Br*, PMID 11132285. Rotation of the unloaded knee (authors from memory).
- Thelen (2003). Muscle deactivation time constants, young and old adults.
- Valle et al. (2006). *BMC Musculoskelet Disord* 7:89. Pendulum test, knee viscosity.
- Wang et al. (1998). *J Biomech* 31:899. Axial range of the humerus (abstract only).
- White and Panjabi. *Clinical Biomechanics of the Spine*, 2nd ed. (1990).
- Winter (2009). *Biomechanics and Motor Control of Human Movement*, 4th ed., table 4.1.
- Zajac (1989); Winters (1990). Muscle deactivation time constants (the defaults OpenSim quotes).

## About the clips

The three clips in the README are stick figures drawn from the library's own output: the simulated bone positions of
a recorded character and ground, re-simulated offline, sampled at 25 frames per second and seen from the side. The
circle is drawn just beyond the head bone. Both panels of a clip are this library, from the same pose on the same
ground with the same settings, except `Biomechanics`: off in Normal mode (left), on in Biomechanics mode (right).
Nothing is edited or hand-picked frame by frame. In Normal mode the host adds the pose aid that suits the start
pose: `KneeBuckle` from a standing pose, a hold of the legs from a kneeling or lying one.

- **Standing fall**: physics from the first frame, 5 s shown.
- **Kneeling fall**: the death animation drops the character to its knees (identical on both sides); physics takes
  over at 2.4 s. Shown from 0.9 s to 5.9 s of the run, from the end of the drop to the knees.
- **Hang and drop**: the body lies on its back; at the first physics frame both wrists are gripped and pulled to two
  fixed points 2.3 m above where they lay (0.43 m apart, the same points on both sides), held for 3.5 s, then let go.
  Shown from 1.0 s after the grip to 3.0 s after the release. The grips are the library's grab constraints. At the
  release the lowest bone hangs 0.54 m (Normal) and 0.51 m (Biomechanics) above the ground; the knees are bent 18° and
  4° (Normal) and 7° and 8° (Biomechanics), and the head is tilted 4° (Normal) and 37° (Biomechanics) from the line of
  the trunk. While the body is being pulled up, the fastest held bone reaches 19.5 m/s (Normal) and 9.6 m/s
  (Biomechanics). After the release no bone moves faster than 5 cm/s from 2.4 s (Normal) and 3.0 s (Biomechanics) on.
