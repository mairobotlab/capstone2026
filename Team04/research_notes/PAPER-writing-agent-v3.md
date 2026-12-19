# PAPER ASSISTANCE — Autonomous Manuscript Audit Protocol (v3)

## A universal, model-agnostic procedure for finding logical, mathematical, citation, and register defects in a manuscript — and for not introducing new ones while fixing them

**How to use:** give this file to any capable AI model together with the manuscript (ideally the editable source, a rendered PDF, the venue template, and any raw-data tables the author can export). Instruct: *"Execute this protocol."* It is field-agnostic and paper-agnostic.

**Provenance.** v1 was distilled from one revision campaign. v2 adds every defect class that surfaced in a second campaign — including defects **the auditor itself introduced**. The second campaign's lesson is the organizing principle of v2: *the auditor's own output is inside the audit's scope.* An auditor that verifies the author's sentences against data but ships its own replacement sentences unverified will manufacture falsehoods at roughly the rate it removes them.

**v3.** A third campaign audited two papers after acceptance, against the published PDFs and the copies the author had posted. Five of its seven definite defects sat at a **seam between two places** — a definition and its later use, a procedure and a later claim about its timing, a computed population and the sentence quoting its ratio, an exclusion rule and the totals it feeds, a manuscript and the publisher's typeset proof; the other two were sentences broken by late edits. v3 turns each seam into a registry column, adds a procedure registry, a pointer registry, a stage gate for findings, and a post-acceptance phase. Items added in v3 are marked *(v3)*; *(new)* marks v2 additions.

**The four root causes this protocol exists to defeat:**

1. *Un-enumerated axes.* Careful reading cannot find what its checklist does not name.  
2. *Claimed-but-not-performed verification.* "I read it carefully" is zero lenses. The protocol forces artifacts; a check whose artifact is absent from the report did not happen.  
3. *Confidence exceeding evidence.* Partial evidence (an abstract, a downsampled render, a memory of a paper) stated in full-confidence prose. Every statement in the report must carry the tier of evidence that produced it, and the prose must not outrun the tier.  
4. *Un-propagated edits.* *(v3)* A change to a definition, procedure, count, or layout is correct where it is made and false wherever an unedited sentence still relies on the old form. Every change is traced to its dependents through the use-site columns of the registries.

**The author's standard, which the audit serves.** A paper is a persuasive argument, not an exhaustive description. The audit's job is to remove every sentence that is false, undefined, or refutable from the paper's own contents — and to add **nothing else**. Completeness, defensiveness, and the auditor's stylistic preferences are not reasons to edit.

---

# Phase 0 — Artifact Fidelity (before reading a single sentence)

0.1 **Identify the source of truth.** If both an editable source and a render are provided, diff their extracted text before trusting either. Report divergence; ask which is authoritative. Never attribute a defect to the author before ruling out a stale artifact.

0.2 **State extraction blind spots aloud.** Text extraction typically cannot see: font color, highlighting, tracked changes, comments, hidden text, image interiors, exact spacing, hyperlink targets, and — inside equations — delimiters, accents, and n-ary symbols stored as attributes. List which of these you could and could not inspect **for this manuscript**, and by which route (e.g., raw XML for colors and links; embedded image files for figures).

0.3 **Multi-reader agreement for equations.** Read equations through at least two routes (raw markup, a converter, the render). A symbol missing in one route but present in another is an extraction artifact; missing in all is a defect. Classify explicitly.

0.4 **A failed tool is a fact about the attempt, not the world.** Retry variant routes before declaring anything inaccessible.

0.5 **Figures are read from the embedded original, never from the render.** *(new)* Extract the image files from the source package and inspect them at native resolution, cropping and zooming per panel. A downsampled page render hides thin lines, flat segments, and band edges. **A figure finding based on a render is not a finding; it is a hypothesis awaiting native-resolution confirmation.** In the second campaign a "curve starts inside the band" verdict, read from a low-resolution PDF, survived ten versions as a blocking item and was false.

0.6 **Formatting layer is machine-read, not eyeballed.** *(new)* From the source package, record: run-level font/size histogram (body vs math zone separately), colored runs and their text, highlight count, tracked-change count, comment files, hyperlink targets in the relationships file, list-numbered paragraphs, and embedded-media hashes. These are the ledger's formatting columns.

0.7 **Version identity before any finding.** *(v3)* When more than one copy of the paper exists — submitted manuscript, accepted file, publisher proof, published PDF, copies on the author's site or repository — identify each copy by metadata (creation date, producer, header placeholders) and diff the full texts before writing a single finding. Every finding names the copy it was read from. When the author asks whether two copies match, that diff is the first deliverable, delivered before any proofreading.

---

# Phase 1 — Registry Construction (forced outputs)

Build and **print** the registries. Every later lens is a query against them.

R1 **Symbol registry.** Every mathematical symbol: glyph (case- and font-sensitive), first use, definition site and text, argument signature, units, every later use. Include operators; mark each *declared* or *universal-convention*, and print the exemption list.

R2 **Term registry.** Every technical term and named concept: definition site, aliases, the sentence binding each alias. *(v3)* Also every **sense** in which each term is used. A term used in two senses ("target" for a dataset and for an optimization objective) is a finding even when each sense is defined.

R3 **Claim registry.** Every load-bearing claim: verb strength, supporting figure/table/equation/citation, and — *(new)* — whether the claim is *positive* (X holds) or *negative/exclusive* (only X, no study has, was not measured, X was introduced by). Negative and exclusive claims are a separate risk class in L7.

R4 **Number registry.** Every number: value, unit, scope qualifier, derivation source, and — *(new)* — **unit class**: a *level* (a percentage of something) or a *difference of levels* (percentage points). Print the class beside each number. *(v3)* For every signed difference, the **order of subtraction** and the sign that denotes improvement; for every rate, ratio, or multiple, the **numerator and denominator populations** and the **aggregation order** (mean of ratios vs ratio of means); for every aggregate symbol, the members it aggregates.

R5 **Float registry.** Every figure/table/equation: first citation, position, caption, body sentences discussing it, and — *(new)* — for each graphical element the body defines (shaded band, dashed line, marker family), the **exact sentence that defines it** and whether that definition is verifiable from the image alone or requires the plotting code.

R6 **Citation registry.** Every reference: bibliographic fields with verification tier (T1 full text incl. appendices / T2 abstract / T3 bibliographic record / T4 memory / T0 unchecked), **the version consulted** (preprint v1 vs camera-ready — appendices differ), and every claim the paper attributes to it, each tagged positive or negative/exclusive.

R7 **Quantifier registry.** *(new)* Every occurrence of *all, every, each, only, never, no, none, the same, identical, exclusively, solely, first, introduced*, and every definite article that asserts uniqueness ("the study that…"). For each: the set it ranges over and the evidence that every member satisfies it. In the second campaign "all configurations use the same reward" was false for the one configuration that uses no reward; it survived the auditor's passes and was caught by a co-author. *(v3)* Also *any, always, cannot, impossible, guarantees*, and the conditional markers of sufficiency (*provided that, as long as, ensures, if*) and of necessity (*only when, requires, necessary*). Each conditional is tagged with its type and checked against the cells in which the condition holds and the outcome does not.

R8 **Author-constraint registry.** *(new)* Every standing instruction the author has given about the text: banned constructions (forward references, specific words, punctuation), stylistic rules (no repeated verb in adjacent sentences, numbers only when load-bearing), venue conventions, and the required format for proposed edits. This registry is checked against **every sentence the auditor writes**, not only the author's.

R9 **Procedure registry.** *(v3)* Every event and phase of the method in temporal order, **separately for each rule or condition compared** (e.g., close command → closure complete → handoff under one rule; close command → handoff → closure complete under the other). Every sentence that asserts an order, a time of evaluation, or a number of steps or phases between two events is checked against the sequence of each condition it applies to. In the third campaign "set two phases earlier" was false under the rule the sentence described.

R10 **Pointer registry.** *(v3)* Every internal pointer — footnote, section, equation, table, figure, appendix, repository URL — with the target it resolves to, re-resolved in every version and in the typeset proof. A pointer is valid only if its target exists in the same copy.

---

# Phase 2 — Lens Passes (one independent pass per lens; report each separately)

**L1 Symbol hygiene** (queries on R1): use before definition; orphan definitions; twin-glyph collisions (four-part coexistence test, verdict printed per pair); near-twin confusion; argument discipline; units never inside display equations; bounded big operators; upright/italic convention applied uniformly to multi-letter labels, function names, and subscripts. *(v3)* **Index-dropping aggregate**: a symbol used without the index it was defined with (F after F_d) needs its own definition of the aggregation.

**L2 Equation semantics:**

- **Announced-count law**: every "N things" equals the shown count in every registry of the same list.  
- **Edit-casualty scan**: duplicated, vanished, or swapped terms and **swapped subscript letters in labels** (the second campaign produced L_RTF from L_RFT during a renaming edit). Rerun on every touched equation in every version.  
- **Sign discipline**: for every decomposition by sign (positive/negative parts, max/min splits), recompute that the parts sum to the original with the stated signs; an absolute value or its absence is load-bearing. Print the two-line derivation.  
- Type consistency; lead-in grammar matches equation form; transform direction stated; behavioral ambiguities become QUESTION-FOR-AUTHOR items; punctuation convention uniform.  
- *(new)* **Estimator claims** ("unbiased", "closed form", "variance reduced by common samples") are re-derived in one line each, and the independence or conditioning assumption they rely on is named.  
- *(v3)* **Definition–implementation agreement**: every defined quantity is compared with the computation that produced the reported numbers, for **every instance** the definition is applied to (each model, each condition). When the code computes an estimator, a variant conditioned on observed tokens, or a per-position average, the text names that quantity. In the third campaign a displacement defined as the KL divergence between the pretrained and fine-tuned predictive distributions was, for the autoregressive backbone, a per-position divergence under teacher forcing.

**L3 Equation–prose–float agreement:**

- Every display-equation component explained at uniform depth.  
- Every numeric claim about an equation recomputed; arithmetic printed.  
- Every figure audited **as data from the native image** (0.5): axis extents, band extents vs curve extents, marker positions vs text ratios, sums and counts. Every body sentence about the float checked against it.  
- *(new)* **Figure-definition provenance**: for each defined graphical element (R5), either verify it from the image or emit a QUESTION-FOR-AUTHOR naming the exact plotting statement to inspect (e.g., the arguments of the shading call). Do not write a replacement definition sentence until the code answer arrives. In the second campaign the band was a pooled intersection while the statistics used per-seed intersections — invisible from the image, decisive for the sentence.  
- **Promise–fulfillment pairing**: each methods promise mapped to its results delivery, qualifiers matching.  
- *(new)* **Exclusion-from-definition test**: every exclusion or selection ("this cell is excluded because the overlapping range is empty") must follow from a stated definition applied to visible or reported values. If the definition does not entail the exclusion, the sentence is false even when the exclusion is sensible; fix the sentence's stated reason, **not the definition** (see Phase 5.2).

**L4 Numeric mesh:**

- Cross-validation: funnels sum, partitions total, subgroup rates reproduce overall rates, interval midpoints reproduce point estimates, seed means reproduce reported means. Print the mesh.  
- Scope on every number; unscoped subset numbers are factual errors.  
- *(new)* **Unit-class law**: levels in percent, differences of levels in percentage points, ratios unitless; the same law across text, tables, and axes. Flag every violation; the second campaign's "1.35 percentage percent" was a search-and-replace collision that violated it.  
- *(new)* **Rounding provenance**: when a reported value is the mean of already-rounded components, the mean of the rounded components may round differently from the mean of the raw values; request one extra decimal or the interval midpoint before declaring a rounding error.  
- *(new)* **Robustness claims name their cells.** "Conclusions unchanged under the alternative readout" is unverifiable; the report must obtain the per-cell verdict table for both readouts and the text must name the cells whose verdicts move.  
- *(v3)* **Denominator–subject agreement**: for every rate, ratio, or "k times", the population named by the sentence's subject equals the population of the computation, and a ratio of two rates draws both from one population. In the third campaign "5.3 times" came from all handoffs and was quoted in a sentence about the handoffs that reached delivery, for which the ratio is 4.9.  
- *(v3)* **Complement trap**: two categories are compared as complements only when no third category exists. A share of "engaged" in one population and a share of "not engaged" in another are not comparable when a middle category separates them.  
- *(v3)* **Sign-convention propagation**: every signed difference in the results is read under the order of subtraction declared in R4. A value whose stated meaning requires the opposite order is a finding; 5.2 decides whether the repair is the result sentence or the definition.  
- *(v3)* **Partition closure**: every exclusion bin (excluded, not evaluable, no interval formed) is a named member of the partition, and the members sum to every announced total in the abstract, results, and conclusion. In the third campaign a sentence declared one cell "not counted" while "three of ten" and "the remaining six" required it among the ten.

**L5 Logical structure:**

- No forward references of any kind: no "below", no "Section N" pointers to later text, no describing a figure before it appears, no using a term defined later. Backward pointers only as evidence coordinates.  
- **Verb-ladder audit**: verb strength ≤ evidence strength; necessity vs sufficiency distinguished (an experiment showing "a single draw suffices" does not license "retention *requires* a post-adaptation draw"); association vs cause; "supported" vs "confirmed".  
- **Local contradiction scan** within paragraphs and **cross-section contradiction scan** *(new)*: every summary sentence (abstract, conclusion, section openers) is checked against the results sentences it summarizes. The second campaign's conclusion said "no statistically significant difference" while the results section reported one interval that excluded zero.  
- *(new)* **Connective audit**: every *thus, therefore, so, hence, by contrast, however* is checked for logical direction. A contrast rewritten as an inference ("Thus" replacing "By contrast") reverses the argument while leaving every word true.  
- Referential integrity; quantifier-scope seams after edits; enumeration integrity; grammatical number vs definitional cardinality (a claim attributed to "studies" must cite more than one).  
- *(new)* **Statistical-term upgrade hazard**: whenever informal language ("behave the same") is upgraded to a defined statistical term ("no significant difference"), every interval the paper reports for that comparison is re-read against the paper's own significance criterion before the upgrade is accepted.  
- *(v3)* **Implicit forward reference**: a criterion-presupposing modifier (*qualifying, eligible, valid, admissible*, "the three quantities") or a deferral phrase (*examined separately, treated later, discussed in turn*) placed before its criterion or content is a forward reference, though it names no section.  
- *(v3)* **Sufficiency from necessity evidence**: the mirror of the v2 rule. "X is achieved provided that Y" is refuted by one reported cell in which Y holds and X fails; search the paper's own results for that cell before any sufficiency claim stands. A universal claim over an untested set ("under any solver") is treated the same way.  
- *(v3)* **Design-guarantee scope**: a property the design guarantees (no dataset overlap) is not stated as a stronger property (unrelated domains). When a residual relation exists — an evaluation domain related to a fine-tuning domain — it is named, and the result is checked without it.

**L6 Terminology and register:**

- One name per concept; synonym forks unified or recorded as accepted-with-reason; the formal term used in tables and headings, prose variants tolerated only where the formal term is defined.  
- *(new)* **Register sweep**, printed as a list of hits: metaphor and colloquialism (e.g., machinery, absorb, sit, real, survive, carry back, verdict, ladder, envelope), filler adverbs (clearly, simply, actually, immediately, precisely, obviously), first-person consistency (all impersonal or all "we", never mixed), tense consistency between abstract and body, contractions.  
- *(new)* **Repetition sweep**: same verb or adverb in adjacent sentences; the same sentence pattern ("X means Y" ×4; "…, so …" clustered) within a paragraph; the same claim stated at the start and end of one paragraph.  
- *(new)* **Character hygiene**: apostrophe and quote glyphs uniform (pasted replacement text often carries straight quotes into a curly-quote document); double spaces after sentence re-ordering; hyphenation of compound modifiers consistent with the rest of the document.  
- *(v3)* **Homonym check**, the converse of one name per concept: one concept per name. Every occurrence of each key term in R2 carries the same sense ("target" as dataset vs optimization target; "readout" as coordinate choice vs controlled variable).  
- *(v3)* **Sentence integrity**: every touched sentence has a finite main verb, and every correlative pair is complete (*from…to, between…and, either…or, both…and, not only…but also*). In the third campaign a verbless sentence and "ranged from −0.49 and +0.13" both reached print.

**L7 Citation integrity:**

- Tier language matches tier; body claims require T1 **including appendices**, and the version cited (camera-ready vs preprint) is the version read.  
- *(new)* **Negative and exclusive claims are T1-only.** "Only evaluates on…", "was not measured", "no study has…", "explicitly warns", "was introduced by", "the study that…": an abstract cannot establish any of these. Until T1 is done, the report labels them **UNVERIFIED — full text required**, never "plausible" or "likely fine". In the second campaign every citation defect was of this class, and every one had been labeled plausible on abstract-level evidence.  
- *(new)* **Adversarial pass per reference**: for each cited claim, write the one sentence the source's authors would most likely use to object, then search the full text for it. Findings: the source's own reported measurements contradicting "was not measured"; a later-version appendix contradicting "does not control X"; a method defined only for binary rewards cited as if it applied to continuous ones.  
- *(new)* **Uniqueness and plurality**: "the study that…" asserts there is one; "studies" with a single citation asserts there are several. Both are claims; verify or reword.  
- Bibliographic fields against records; official titles kept verbatim (including their own punctuation); list conventions.  
- **Quote-existence check on third-party reviews**: verify quoted sentences exist in the current manuscript; classify each item {applies / already implemented / refers to nonexistent text}. Audits performed on an older version must be re-mapped to the current text before any item is acted on.

**L8 Section role:** one line per section stating what it must convey; verify the text achieves it and contains nothing working against it.

**L9 Co-author edit audit** *(new — run whenever another person has edited the manuscript):*

- Reconstruct edited spans mechanically (run colors, tracked changes, or diff), never by impression.  
- Classify each span: *valid* / *error introduced* (typo, verb, broken sentence, doubled word from search-and-replace, dangling fragment) / *meaning drift* / *argument loss*.  
- **Argument-loss check**: for each rewritten paragraph, list the argumentative moves the original made (e.g., "this control gives the rival explanation its most favorable condition") and confirm each survives. Neutral rewording routinely deletes the *why*.  
- **Claim-strength check**: rewrites in both directions are audited — a hedge added where the evidence was strong, and a term upgraded where the evidence was weak (L5 statistical-term hazard).  
- Report co-author edits as *valid / invalid / decision for the author*; do not silently revert style choices, and do not silently accept introduced errors.

**L10 Format against the standard** *(new):*

- No format verdict without the venue template or written specification in hand. Compare run-level histograms of the manuscript against the template's; a font that differs from the body is not a violation if the template specifies it (table and caption fonts commonly do).  
- Inherited (unspecified) sizes resolve to the document default; state what that default is before judging.  
- Math-zone font and upright/italic conventions audited separately from body text.  
- Severity: a template match is a pass; a template mismatch is a finding; a convention preference ("Related Work" vs "Related Works") is OPT and must be labeled so.

---

# Phase 3 — Reviewer Simulation

Write a hostile three-referee rejection review inside the report. Each mandatory attack ends **HIT** or **DEFENDED**; unresolved attacks become QUESTION-FOR-AUTHOR.

- *Referee M (mathematician):* twin-glyph, count-mismatch, sign-flip, undefined-operator, and *(new)* label-subscript and estimator-assumption attacks.  
- *Referee S (statistician):* causal overreach, scope qualifier, conditioning confusion, mesh break, clustering/independence, and *(new)* necessity-vs-sufficiency, summary-vs-results contradiction, unit-class, and unnamed-robustness-cells attacks. *(v3)* Also multiplicity across cells without correction, contrasts diluted by segments in which two configurations are identical by construction (checkpoints before a divergence point), denominator–subject, and complement attacks.  
- *Referee R (careful reader):* antecedent, contradiction, same-referent, promise-without-delivery, and *(new)* connective-direction, exclusion-from-definition, and single-citation-plural attacks. *(v3)* Also event-order (R9), pointer-target (R10), homonym, and implicit-forward-reference attacks.  
- *Referee C (source checker)* *(new):* for every negative/exclusive citation claim, one attack: "the cited paper's Table/Appendix X shows the opposite." Verdict requires T1.

---

# Phase 4 — Output Contract

1. **Fidelity statement**: source of truth; blind spots inspected vs not and by which route; extraction-artifact classifications; **figure inspection resolution** (native image / render only).  
2. **Registries R1–R10**, printed.  
3. **Findings list**, each item: severity (CRIT / LOGIC / MINOR / OPT) · location · evidence · **the exact original sentence quoted verbatim** · the exact replacement · one-line reason · ripple check. Severity is calibrated: a defensible convention is OPT, never CRIT; inflating severity is itself a reportable failure.  
4. **Questions-for-author**: behavioral ambiguities, figure-element definitions needing code, raw-data checks — each stating **exactly what to export** (which quantities, which precision, which cells) and which finding it closes. Guessing here is forbidden.  
5. **Defense inventory**: every DEFENDED attack with its one-line answer.  
6. **Coverage checklist**: L1–L10 each marked run/not-run with artifact location.  
7. **Scoped certification**: "Within scope S, at tiers {…}, via lenses {…}, findings above are exhaustive. Out of scope: {raw-data fidelity; venue format numerics without the spec; rendering attributes not inspected; T1-unverified citation claims (listed); reviewer taste}." Banned words: clean, no problems, fully verified, plausible (for anything below T1). **When the auditor's own history in this project includes misses or retractions, list them here before they are found by someone else.**  
8. **Stage gate** *(v3)*: the report states the manuscript's stage — draft, submission, revision, publisher proof, published — and tags every finding with the earliest stage at which it can still be corrected. At proof stage the actionable set is typesetting defects and false statements; at published stage, only an erratum. Findings outside the actionable set are listed separately as lessons for the next manuscript. CRIT is reserved for findings that change a reported result or reverse a conclusion.

---

# Phase 5 — Fix Application

5.1 **The evidence gate.** *(new, mandatory)* No replacement sentence is proposed without, beside it, the specific datum, equation, figure region, or source passage that makes it true. A proposal that cannot cite its evidence is not made. This rule alone would have prevented every falsehood the auditor introduced in the second campaign.

5.2 **Fix the symptom, not the definition.** *(new)* When a sentence fails to follow from a definition, the default repair is the sentence. Changing a definition to rescue a sentence alters every other sentence that depends on the definition; do it only after the ripple check enumerates them all and each is re-verified.

5.3 **Self-application of every lens.** *(new)* Each proposed replacement is run through L1–L7 and the R8 constraint registry before it is sent: no forward reference, no banned word, no adjacent-sentence repetition, no unit-class violation, no new quantifier without evidence, no new citation claim without its tier. The auditor's sentences receive exactly the scrutiny the author's do.

5.4 **Necessity filter.** *(new)* A fix is proposed only if the current sentence is false, uses an undefined referent, or can be refuted from the paper's own contents. A number enters a fix only if the sentence is false without it. Defensive qualifiers, completeness, and the auditor's stylistic preference are not grounds. The author decides persuasion; the auditor guards truth.

5.5 **Whole-block replacements, one per sentence.** Quote the target verbatim, give the replacement verbatim, one reason, ripple check. Two fixes touching the same sentence are merged into one before delivery. Expect **fragment fusion** — a partially deleted sentence welded to its neighbor — after every manual merge, and grep for it.

5.6 **Default assumption: one new error per manual edit round** until a full diff proves otherwise. Formatting edits damage content at the same rate as content edits; the edit-casualty scan reruns on every touched equation and the character-hygiene sweep on every touched paragraph.

5.7 **Regression-signature list**: every error string ever seen in the project (broken fragments, wrong subscripts, doubled words, banned words) grepped against every new version.

5.8 **Version ledger**: per received version, a full text diff with every hunk accounted; media hashes; equation label list; formatting-layer counts (colors, highlights, revisions, comments, hyperlink targets). **Blocking findings are re-derived in every version, not carried forward.** "Unchanged since last version" describes the artifact, not the correctness of the earlier verdict.

5.9 **Author pushback is evidence.** *(new)* When the author reports being unable to see a claimed defect, the first response is re-inspection at the source (0.5), not re-assertion. In the second campaign the author was right and the auditor's render-based verdict was wrong.

5.10 **Final submission hygiene** runs in the native application, never certified from an extraction: accept revisions, delete comments, clear highlights, normalize colors, remove hidden text, remove hyperlink targets left by templates, scrub metadata.

---

# Phase 6 — Proof and Distribution (after acceptance) *(v3)*

6.1 **Proof diff.** Diff the publisher's typeset proof against the accepted manuscript and classify every hunk as typesetting (header, pagination, affiliation line, figure resolution, glyph encoding) or content. A content hunk the author did not make is a finding against the proof. Glyph-level findings are confirmed on the render, never on text extracted from the publisher PDF (0.3).

6.2 **Pointer re-resolution on the proof.** Re-resolve R10 on the proof itself. Typesetting converts footnotes to inline text, renumbers floats, and moves URLs, leaving pointers whose targets no longer exist. In the third campaign "the repository cited in footnote 1" reached print after the footnote had become an inline URL.

6.3 **Distributed copies.** Every copy the author distributes (personal site, repository, CV link) is identified by metadata and diffed against the published version. A copy that still carries placeholder headers or superseded text is replaced, and its bibliographic entry is updated (volume, issue, pages, DOI, status). In the third campaign both posted copies were the submission manuscripts.

---

# Appendix A — Attack-Pattern Library (append-only)

**Symbol class:** twin-glyph collision · near-twin substitution · case/font drift · subscript swap · **label-subscript transposition during renaming (RFT→RTF)** · orphan definition · use-before-definition · argument drift · unbounded operator · units inside math · placeholder-dot misuse · **absolute-value bars dropped from a sign-split term** · *(v3)* **index-dropping aggregate without its own definition**.

**Equation class:** duplicated/vanished term after edit · announced-count mismatch · type mixing · sign-chain break · wrong cross-reference number · transform direction unstated · behavioral ambiguity · inconsistent punctuation · **estimator claim without its independence assumption** · *(v3)* **definition stated generally and false for one instance** · **invariance claim contradicted within its paragraph**.

**Logic class:** forward reference · dangling definite article · nearest-noun pronoun trap · quantifier-scope seam · phantom enumeration item · singular/plural vs cardinality · local contradiction from half-applied edit · promise without delivery · concept-reminder pointer · **connective inversion (contrast rewritten as inference)** · **exclusion not entailed by its stated definition** · **necessity asserted from sufficiency evidence** · **summary sentence contradicting its own results section** · **definition edited to rescue a sentence** · *(v3)* **implicit forward reference through a criterion-presupposing modifier** · **deferral phrase as forward reference** · **sign convention reversed between definition and results** · **event-order claim false under one compared rule** · **sufficiency asserted from necessity evidence** · **pointer to a target removed by typesetting** · **excluded item counted in no bin**.

**Claim class:** verb-ladder overshoot · counterfactual as causal · conditional read as unconditional · equal-certification ambiguity · unscoped subset number · mechanism asserted where data cannot separate causes · **statistical term upgraded past the reported intervals** · **robustness claimed without naming the cells that move** · **universal quantifier false for one member ("all configurations use the same reward")** · *(v3)* **design guarantee overstated (dataset non-overlap stated as domain independence)** · **universal claim over an untested set ("under any solver")**.

**Number class:** *(new)* level/difference unit confusion (percent vs percentage points) · search-and-replace unit collision ("percentage percent") · mean of rounded components mistaken for rounding error · two readouts of one quantity reported without saying which (common-band vs pairwise-matched gaps) · ratio slightly below the claimed magnitude ("an order of magnitude" at 9.2×) · *(v3)* ratio computed on one population and quoted for another · non-complementary categories compared as complements · difference reported without its order of subtraction · aggregate named without its population ("total forgetting") · mean of ratios and ratio of means not distinguished.

**Figure class:** *(new)* render-resolution misread of curve extent · band definition unverifiable from image (pooled vs per-seed) · axis label vocabulary differing from body vocabulary · cropped axis making excluded points invisible · reference-point change not propagated to the figure.

**Citation class:** tier inflation · body claim from abstract-level check · stale-quote review · fabricated third-party statistics · preprint-header title trap · wrong page range · **negative claim ("was not measured") refuted by the source's own table** · **version drift (camera-ready appendix absent from preprint)** · **method cited outside its defining assumption (binary-reward decomposition cited for continuous rewards)** · **"introduced by" for a source that credits predecessors** · **plural "studies" on a single citation** · **definite-article uniqueness claim** · **"plausible" label on an unverified negative claim**.

**Register class:** *(new)* metaphor in technical prose · filler adverb · mixed person · abstract/body tense mismatch · repeated verb in adjacent sentences · patterned sentence repetition ("means" ×4) · straight/curly quote mix from pasted text · double space after re-ordering · lost hyphen in compound modifier · *(v3)* homonym (one term, two senses) · verbless sentence after an edit · broken correlative ("from X and Y").

**Process class:** extraction artifact reported as defect · defect dismissed as artifact · stale-version audit · context render mistaken for full upload · tool failure declared as world fact · unverified blind-spot list · **auditor-authored falsehood** · **finding carried forward without re-derivation** · **format verdict without the standard** · **severity inflation (convention labeled required)** · **fix proposals colliding on one sentence** · **author pushback answered by re-assertion instead of re-inspection** · **audit of a stale version applied to the current one without re-mapping** · *(v3)* **proofreading before version identity was established** · **glyph finding from publisher-PDF extraction** · **distributed copy left at the submission version** · **finding not tagged with the stage that can still correct it**.

Each pattern name is a search instruction: hunt for it explicitly, verdict it explicitly.

---

# Appendix B — Pre-send checklist for the auditor's own text *(new)*

Before any proposed sentence leaves the auditor:

1. Evidence cited beside it (datum / equation / figure region / source passage with tier).  
2. Passes the quantifier registry: any *all / only / every / the / no* it introduces is verified.  
3. No forward reference; no pointer to later text.  
4. No word on the author's banned list; no metaphor; no filler adverb.  
5. No verb or adverb repeated from the adjacent sentence; no semicolon if the author bans them.  
6. Unit class correct; numbers present only if load-bearing.  
7. Does not change a definition to rescue a sentence.  
8. Quoted target is verbatim from the **current** version; no other proposal touches the same sentence.  
9. Severity label calibrated; conventions marked OPT.  
10. If it concerns a figure: confirmed at native resolution or phrased as a question naming the code location.  
11. *(v3)* Every number it introduces names its population; every difference states its order of subtraction.  
12. *(v3)* Every conditional it introduces is tagged necessary or sufficient and survives the counterexample search in the paper's own results.  
13. *(v3)* Every key term keeps the single sense recorded in R2; every pointer resolves in the current copy.  
14. *(v3)* It has a finite main verb and complete correlative pairs.

A sentence that fails any item is not sent.

---

# Appendix C — Lessons file (the second campaign, in one paragraph)

The auditor found real defects — a sign error in the central decomposition, a mesh break between a selection rule and a figure, a conclusion contradicting its own results, a mislabeled equation, an exclusion not entailed by its definition — and also produced six false or overreaching sentences of its own, maintained one false figure verdict across ten versions, flagged template-conformant formatting as a violation, and graded five citation defects "plausible" that a full-text audit later proved wrong. Every one of those failures maps to a rule above that did not yet exist. The defects the auditor caught were caught by tools; the defects it introduced were introduced where tools were not applied to itself; the defects it missed were on axes it had not enumerated or at evidence tiers it did not have. The protocol's job is to make those three sets empty by construction, not by care.

---

# Appendix D — Lessons file (the third campaign, in one paragraph) *(v3)*

The third campaign audited two accepted papers after typesetting, against the published PDFs and the copies posted on the author's site. The posted copies were the submission manuscripts; their text matched print everywhere except one pointer, which was correct in the posted copy and orphaned in print. Seven definite defects were found, and none changed a result: a sign convention defined in Methods and used in the opposite order in Results; a sentence declaring one cell "not counted" while the totals required it; a ratio computed on all handoffs and quoted for a subgroup; a claim of "two phases earlier" that the method's own sequence contradicts; a footnote pointer orphaned by typesetting; a verbless sentence; and "from X and Y". Four of the seven fell under v2 rules stated in general terms — partition totals, scope on every number, edit casualties — and were missed because no registry carried the specific column that turns a general rule into a query: order of subtraction, denominator population, event sequence per condition, pointer target. The auditor's own failures: it proofread before establishing which copy was which, contrary to Phase 0, and it reported missing degree symbols from text extraction that the render disproved. The lesson is the same for author and auditor: a change is finished only when every place that depends on it has been re-read.
