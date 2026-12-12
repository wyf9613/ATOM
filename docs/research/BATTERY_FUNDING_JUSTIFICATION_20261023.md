# ATOM — Mobile Power Funding Discussion Form

**Prepared for:** Chemical Engineering project group and project supervisors  
**Date:** 23 October 2026  
**Status:** Draft for discussion; funding, supplier quotation and hardware acceptance pending.  
**Purpose:** Supplement the 19 October Rev06 BOM with a detailed justification for one shared onboard arm/computer power system. This form does not revise that BOM or authorise an order.

## 1. Decision requested

Approve funding in principle for **one integrated onboard power station**, retaining **BLUETTI Elite 100 V2 AU** as the existing preferred candidate and obtaining a comparable DJI quotation. The proposed discussion ceiling is **AUD 1,399**, comprising a conservative **AUD 1,299 station reference plus AUD 100 installation/freight allowance**. Actual expenditure should follow the accepted university quotation and the release conditions in Section 5.

Rev06 requested AUD 1,099 (999 + 100). The BLUETTI page displayed AUD 1,299 during this review; other AU promotional displays differed. The proposed higher ceiling awaits approval and a formal quote. A suitable AUD 999 offer would retain the AUD 1,099 total. [S3]

| Discussion field | Proposed position / response |
| --- | --- |
| Asset to fund | One complete energy system for the UF850 original AC controller and onboard computer |
| Chemical Engineering contribution sought | Up to AUD 1,399, subject to quote; approver to confirm the ceiling |
| Mechatronics contribution | Existing Rev06 electrical parts and Pi kit: AUD 602.96; assembly, integration and test work |
| Intended operating session | Approximately 2 hours between charging opportunities; capacity remains provisional |

### Why this is necessary for the shared project

ATOM is intended to transport and manipulate laboratory items between workstations. During travel, its arm controller and computer need local energy. A wall lead limits the route and can snag, be run over or require manual handling. Tracer's traction battery does not establish a suitable supply for the arm.

Without onboard power, demonstrations remain stationary or require staff to disconnect, relocate, reconnect and restore the system. Neither demonstrates the intended continuous untethered workflow. The arm can remain stowed during travel; this request does not require simultaneous driving and manipulation.

Chemical Engineering gains a reusable asset for developing station-to-station laboratory workflows and supervised trials. These are expected project benefits; mobile laboratory operation remains to be validated.

**Proposed scope:** Station AC outlet → original UF850 AC controller → arm and approved tool loads. A second AC outlet → original Pi power supply → computer and its peripherals. Tracer retains its original traction battery and BMS. Buy one station, without solar panels, alternator chargers or drone accessories.

<!-- PAGEBREAK -->

## 2. Electrical requirement: power and energy answer different questions

**Power (W)** determines whether the source can support the instantaneous load. **Energy (Wh)** determines duration. Adequate Wh cannot compensate for an undersized inverter; higher rated W cannot compensate for insufficient energy.

| Requirement | Evidence / planning basis | Selection implication |
| --- | --- | --- |
| Preserve the delivered AC interface | User confirmed wall-AC operation. UF850 AC controller accepts 100–240 V AC; its interface guide gives 47–63 Hz. [S1] | Use AU AC output and original leads. A 24 V battery cannot directly feed this AC input. |
| Allow for changing arm demand | UF850 lists typical 240 W, maximum 1,000 W and recommended supply power 500 W. [S2] | Typical power alone is insufficient for inverter selection. These figures are not measured wall-input or startup peaks. |
| Include the computer and tools | Combined installed demand is unmeasured. A provisional 100 W auxiliary allowance is used only for paper screening. | Measure the complete system; count arm-powered tool loads once and include external peripherals. |
| Screen a practical inverter class | Preferred candidate provides 1,800 W rated AC output at 230 V, 50/60 Hz. [S4] | 1,000 W + 100 W = 1,100 W leaves 700 W of paper rating margin; controller losses and inrush can reduce or exhaust it. |
| Carry enough session energy | Target is 2 h; actual mean load depends on waiting, travel, arm speed, payload and task duty cycle. | Screen 1,024 Wh first, then confirm capacity from a representative measured cycle. |

The manufacturer's 500 W recommendation is relevant, but does not establish a complete arm-plus-computer supply or resolve the separately published 1,000 W maximum. The 1,800 W class is a project screening choice with additional output margin, not a measured minimum requirement. Startup, power factor, short overload duration and braking compatibility still determine suitability. The separate UF850 DC controller is a different hardware route, requiring its own quotation and integration review. [S1, S2]

<!-- PAGEBREAK -->

## 2. Session energy and commissioning (continued)

Use the same planning model as Rev06: **duration (h) = nominal energy (Wh) × 0.80 ÷ combined average AC load (W)**. The 0.80 factor is an assumed aggregate allowance for conversion, station consumption and energy reserve, not a measured efficiency. All loads below are hypothetical constant averages at the station AC outputs; traction energy is excluded.

| Assumed combined average AC load | Estimated duration from 1,024 Wh | Meets 2 h in this model? |
| --- | --- | --- |
| 300 W | 2.73 h | Yes |
| 400 W | 2.05 h | Just |
| 500 W | 1.64 h | No |
| 800 W | 1.02 h | No |
| 1,000 W | 0.82 h | No |

**Two-hour threshold:** 1,024 × 0.80 ÷ 2 = **409.6 W average**. A 2,048 Wh unit raises that threshold to 819.2 W under the same assumptions. At 500 W, two hours requires at least 1,250 Wh nominal under this model. Increasing output watts alone does not increase these durations.

**Evidence status:** Zero physical power/runtime test samples; measurement uncertainty is therefore unknown. Changing the assumed usable factor from 0.70 to 0.85 changes the 1,024 Wh two-hour threshold to 358.4–435.2 W. This is assumption sensitivity, not a confidence interval. Capacity must be revisited if the representative load exceeds the planning threshold.

### Proposed initial commissioning protocol

| Activity / owner | Proposed evidence and completion criterion |
| --- | --- |
| Team + qualified electrical support | Record V, A, W/VA, transient duration and temperatures during startup, enable, representative motion and controlled stopping; no unexpected trip or reset |
| Team, representative session | Minimum 3 independent sessions of the agreed approximately 2 h workflow; record payload, speed, duty cycle, ambient temperature and initial/final SOC; meet the agreed reserve without loss of supply |
| Team + supervisors | Record retention and authorised travel conditions; verify low-energy stop and deliberate restart. Report instrument uncertainty and deviations |

Three sessions are a proposed initial repeatability check, not a reliability or safety certification. No paired tests have been performed. Agree the protocol and reserve threshold before commissioning. Manufacturer and school conditions in Section 5 apply before the relevant tests.

<!-- PAGEBREAK -->

## 3. Why purchase a complete system instead of assembling one?

A separate battery can form a sound engineered solution, but a battery-only price omits the AC supply, charging and external protection. Compare complete supported systems and integration work.

| Function | Integrated station route | Separate battery / inverter route |
| --- | --- | --- |
| Energy storage and battery management | Pack and BMS supplied within one product | Select pack chemistry, voltage range, current capability and BMS behaviour |
| AC conversion and charging | Inverter and mains charging included | Buy and match a suitable inverter and battery charger |
| DC wiring and protection | Internal integration supplied by manufacturer | Design external cables, terminations, fuse coordination, isolation and enclosure |
| Mechanical installation | Retain, ventilate and protect one enclosure | Mount battery, inverter, charger and additional protected wiring |
| Support and acceptance | One main product supplier; robot installation still needs review | Resolve compatibility between suppliers and document the assembled system |

### Documented modular cost example — not the cheapest possible build

This example uses a finished BMS-equipped battery and a named mobile-power inverter. Prices were accessed on 23 October. Its **1,280 Wh** capacity is 25% higher than the candidate's 1,024 Wh; this is a route comparison, not an identical-specification quotation.

| Modular item | Indicative AUD | Basis |
| --- | --- | --- |
| Amptron AT-LFP-24-50AV01 battery | 999.00 | 25.6 V, 50 Ah / 1,280 Wh, 70 A continuous; manufacturer listing [S8] |
| Recommended Amptron 24 V / 20 A charger | 279.00 | Add-on sale price shown with battery; standalone/formal quote needed [S8] |
| Enerdrive EN1120S-X-24V inverter | 1,731.00 | 2,000 W / 24 V model, manufacturer tax-inclusive listing [S9] |
| Protection, wiring, enclosure/mounting and freight | 500.00 | Project allowance only; excludes paid specialist labour |
| **Illustrative complete hardware total** | **3,509.00** | No student labour cost included |

This example is **AUD 2,110 above** the integrated-system ceiling, before paid labour. Cheaper builds may exist: compare complete quotes, duty capability, tax, freight and acceptance work. Self-integration is not automatically cheaper; this example does not prove all modular solutions cost more.

### Why electrical integration is a substantial task

At an illustrative 1,100 W AC and assumed 85% inverter efficiency, DC current is **1,100 ÷ (24 × 0.85) = 53.9 A**; at 21 V, **61.6 A**. These are calculations, not measurements or cable/fuse specifications. At 2,000 W, 21 V and 85% efficiency, approximately 112 A exceeds the example pack's 70 A continuous rating: battery current limits usable inverter output. Ah capacity alone cannot establish this capability.

Mismatched ratings, terminations, charging or protection can cause voltage drop, overheating, trips or unsafe faults. Qualified design can address these risks; ATOM has not demonstrated that design or its tests. A complete station reduces new power-electronics and high-current wiring work, preserving effort for manipulation and mobile integration. Installation and system acceptance remain necessary.

<!-- PAGEBREAK -->

## 4. Model selection and value for money

Seek one AU-market system with adequate output, session energy, manageable mass/envelope, supplier support and supported intended use. **The 1.8 kW class and approximately 1 kWh** are initial screening targets, subject to measurement. Assess them together, rather than selecting by brand, peak watts or Ah alone.

| Candidate | Public station AUD | Nominal energy / rated AC output | Assessment for ATOM |
| --- | --- | --- | --- |
| BLUETTI Elite 100 V2 AU [S3, S4] | 999 in Rev06; 1,299 observed during review; quote required | 1,024 Wh / 1,800 W; about 11.5 kg | Existing preferred candidate; compact 320 × 215 × 250 mm envelope. Same energy class as DJI V2. |
| DJI Power 1000 V2 [S5, S6] | 999 | 1,024 Wh / 2,600 W at 25°C laboratory conditions; about 14.2 kg | More rated output at a potentially lower current price; strong quotation alternative. Same nominal task energy. |
| EcoFlow DELTA 3 Classic [S7] | 1,099 | 1,024 Wh / 1,800 W | Similar electrical class; public page indicates sold out / preorder. Confirm delivery. |
| DJI Power 2000 [S5] | From 1,999 | 2,048 Wh / 3,000 W; about 22 kg | Consider if measured session energy requires more capacity; higher cost and mounting mass. |

Public prices accessed 23 October are not formal quotes or stock confirmation; Rev06 is explicitly historical. D1 stock wording conflicts. DJI specifications come from its official comparison page; solar-bundle prices are excluded. [S5, S6]

### Why retain BLUETTI as the preferred candidate?

1. **Architecture:** Battery, BMS, inverter and AC charging are integrated, retaining the original controller and Pi supply without a new DC-controller route.
2. **Power:** The 1,800 W class offers paper margin over published arm figures and an auxiliary allowance, pending startup/motion testing.
3. **Energy:** The two-hour model is plausible only near or below 410 W average combined load; measure the task profile.
4. **Packaging:** About 2.7 kg lighter than DJI V2, with a compact enclosure. Actual fit, restraint, payload and stability remain to be checked.

At a BLUETTI quote of AUD 1,299 versus DJI V2 at AUD 999, its AUD 300 premium buys no additional nominal energy or rated output. Weight, fit, supported use, delivery or service must justify that premium. Otherwise choose the better supported equivalent; BLUETTI is not uniquely required.

### What would change the selection?

Seek higher output for excessive startup/motion demand; more Wh or a shorter agreed session for excessive energy demand; and a suitable substitute if Section 5 cannot be met. Check platform payload/stability before increasing mass. Similar Wh alone does not qualify a lower-output station.

For servo supply selection use supported continuous and transient ratings. BLUETTI's 2,700 W Power Lifting figure applies to resistive loads and does not increase its actual 1,800 W output; it is not additional arm-drive capacity. [S4]

<!-- PAGEBREAK -->

## 5. Funding, procurement and acceptance plan

| Proposed Chemical Engineering funding scope | AUD | Treatment |
| --- | --- | --- |
| One integrated power station | Up to 1,299.00 | Conservative planning reference; exact AU SKU, tax and supplier quote required |
| Installation consumables and freight | 100.00 | Allowance, not quotation; excludes substantial custom fabrication or paid electrical work |
| **Proposed discussion ceiling** | **1,399.00** | Funding approval sought; not already approved |
| Previous Rev06 ceiling, for comparison | 1,099.00 | Historical 999.00 station + 100.00 allowance |

The Mechatronics Rev06 electrical/Pi package remains **AUD 602.96** and is not charged to this battery request. If the proposed higher ceiling is approved, the combined planning figure is **AUD 2,001.96**; with the historical battery ceiling it is AUD 1,701.96. Candidate stations are alternatives, not cumulative purchases. Prior expenditure and the actual unspent team balance have not been rechecked.

An installation quote exceeding the AUD 100 allowance, or a station exceeding the approved ceiling, requires a revised funding decision before ordering. Savings remain unspent. Obtain an itemised university-addressed quotation covering GST, freight, stock, delivery, warranty and purchasing terms; attach it and the Rev06 BOM to the normal school purchasing submission. Funding approval should not be treated as technical acceptance or an instruction to buy a non-compliant substitute.

### Single consolidated set of release conditions

**Intended use:** The BLUETTI AU-support manual, PDF p5, states: “Do not move the product during operation to avoid poor connections.” Obtain manufacturer written confirmation specifically covering a restrained unit supplying the UF850 controller while Tracer travels, including mounting/vibration and warranty conditions. A mounting bracket alone does not override the instruction. If permission is unavailable, select a documented suitable alternative; stationary use would not fulfil the requested powered-travel purpose. [S4]

**Electrical and installation acceptance:** Confirm the actual controller nameplate and original leads; obtain arm/inverter requirements for startup, overload and braking-energy behaviour; have appropriate university electrical personnel review off-grid earthing/fault protection, AU product documentation, mounting, ventilation, charging location and laboratory restrictions. The system is not approved for chemical spills or hazardous atmospheres. Do not infer robot safety compliance from a BMS, LFP chemistry or product marketing.

**Commissioning and operation:** Review ECO/auto-off and restart settings. Agree a low-energy stop reserve, computer shutdown and recovery procedure, retained-object behaviour on power loss, and hardware emergency-stop arrangement. A software stop is not a hardware emergency stop. One shared station is a common failure point for both arm and computer.

### Proposed acceptance evidence — no results claimed

Before ordering: obtain written configuration/usage replies, the formal quotation and school review. Commissioning then needs a recorded representative workload and an agreed operating reserve. Use the proposed protocol on the capacity page; calculations alone do not pass acceptance.

<!-- PAGEBREAK -->

## 6. Discussion and decision record

### Questions likely to arise in the funding meeting

**“Tracer already has a battery?”** Its propulsion battery has no validated spare-power interface or approved conversion path for this arm. Sharing it adds electrical design work and couples traction and arm energy.

**“Why not a wall cable?”** It supports stationary development; a trailing lead or repeated reconnection prevents the intended continuous untethered workflow.

**“Would a cheap battery/inverter work?”** Possibly, after matching ratings, charging, protection and acceptance. Compare the complete system, as in Section 3, rather than battery-only prices.

**“Why not the cheapest station?”** Compare price after capability, energy, supported use and delivery. Seek competing quotes; BLUETTI is a preference, not a required brand.

**“Is two hours guaranteed?”** No. The 1,024 Wh model requires approximately 410 W or less mean AC load; verify the workflow.

**“What does Chemical Engineering gain?”** A reusable asset enabling mobile-workflow development. Agree custody and future access; Mechatronics contributes integration and testing.

### Record the outcome

| Decision field | Meeting record |
| --- | --- |
| Funding decision | [ ] Approve in principle  [ ] Revise and resubmit  [ ] Defer / decline |
| Approved ceiling, AUD including GST and delivery | ______________________________ |
| Preferred candidate / acceptable alternative | ______________________________ |
| Agreed session duration / workload / reserve | ______________________________ |
| Named owner of quotation and technical follow-up | ______________________________ |
| Funding account / project code / purchasing contact | ______________________________ |
| Asset custodian / storage and charging location | ______________________________ |
| Conditions or information needed | ______________________________ |
| Chemical Engineering approver / date | ______________________________ |
| Mechatronics representative / date | ______________________________ |
| Supervisor / electrical review contact | ______________________________ |

**Suggested meeting resolution:** “Support funding for one suitable onboard power system to enable untethered arm/computer operation. Confirm the spending ceiling and final quoted model after the evidence and acceptance requirements in Section 5 are addressed.”

Funding support, model release and commissioning acceptance are separate decisions. No supplier has been contacted and no order has been placed as part of preparing this form.

<!-- PAGEBREAK -->

## 7. Evidence and attachments

Manufacturer data support screening; project calculations and recommendations are identified separately. Web prices and availability can change. Sources were accessed on 23 October 2026; older project figures are dated explicitly. No physical compatibility or runtime measurements underpin this form.

| ID | Source and evidence used |
| --- | --- |
| S1 | [UFACTORY 850 — Controller Electrical Interface, §3.2–3.3](https://docs.850.ufactory.cc/3.controller_electrical_interface.html): AC input and original cable interface; separate DC-controller architecture. |
| S2 | [UFACTORY 850 — Technical Specifications](https://docs.850.ufactory.cc/8.technical_specifications.html): published arm power and controller ratings, not installed AC measurements. |
| S3 | [BLUETTI AU — Elite 100 V2 product page](https://www.bluettipower.com.au/products/elite-100-v2-portable-power-station): public product/price reference; AUD 1,299 appeared during this review, subsequent retrieval was intermittent. Other promotional displays differed; obtain a formal quote. |
| S4 | [BLUETTI AU-support manual V3.1 (28-page PDF)](https://s4.bluettipower.com/bluetti_lgf/support/2026/05/81a69e72-f8b6-41e9-a057-24a767ff28a5.pdf), linked through [AU support](https://support.bluettipower.com/en-au/products/elite100v2): p5 use restriction, p16 Power Lifting/settings, p21 specifications. |
| S5 | [DJI AU official Power 1000 V2 comparison page](https://store.dji.com/au/product/dji-power-1000-v2-200w-foldable-solar-panel-combo?from=site-nav&set_region=AU): V2/2000 energy, output, mass and 25°C V2 test condition; standalone “from” references only, no solar-bundle price used. |
| S6 | [D1 Store Australia — DJI Power 1000 V2](https://www.d1store.com.au/products/dji-power-1000-v2): AUD 999 standalone tax-inclusive reference; conflicting stock wording. |
| S7 | [EcoFlow AU — DELTA 3 Classic](https://au.ecoflow.com/products/ecoflow-delta-3-classic-portable-power-station): AUD 1,099, 1,024 Wh / 1,800 W and sold-out/preorder wording. |
| S8 | [Amptron — 24 V 50 Ah battery and recommended charger](https://amptron.au/products/classic-24v-50ah-70a-ip67-lifepo4-battery/): AUD 999 battery, 1,280 Wh, 70 A continuous; AUD 279 add-on charger listing. |
| S9 | [Enerdrive / Dometic — EN1120S-X-24V](https://www.enerdrive.com.au/products/2000w-24v-true-sine-wave-inverter-with-ac-transfer-safety-switch): AUD 1,731 tax-inclusive 2,000 W inverter reference. |

### Project attachments to bring to the discussion

- [Rev06 priced BOM source](BOM_PRICED_20261019.md) and [Rev06 procurement PDF](../../output/pdf/ATOM_BOM_Battery_Procurement_2026-10-19_Rev06.pdf), dated 19 October 2026: original funding split and allowances.
- [Battery compatibility audit](BATTERY_COMPATIBILITY_AUDIT_20261019.md): detailed open technical questions and source trail.
- [Shared mobile power options](SHARED_MOBILE_POWER_OPTIONS_20261019.md) and [finished-station comparison](POWER_STATION_COMPARISON_20261019.md): historical alternatives; their older prices are not current quotations.
- Written supplier quotations and configuration replies: **not yet obtained**. Task power/runtime log: **not yet measured**.

**Internal preparation note:** This is a proposed funding justification, not evidence of implemented mobile capability. The higher ceiling and illustrative modular cost update belong to this supplementary form; the 19 October Rev06 workbook and PDF are preserved unchanged.
