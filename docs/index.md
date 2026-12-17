# JS8Core Documentation

Technical architecture, decoding tiers, and DSP validation reports for **JS8Core**.

---

## Modems
* JS8-80/JS8-160 [Specification Sheet](JS8_80.md) - New modems introduced in JS8Core v2

## Decoder Architecture & Tiers
* [Primary Decode](primary-decode.md) — Baseline decoding stage and performance ([Results 
JSON](primary-decode-results.json))
* [Enhanced Decode](enhanced-decode.md) — Second-tier adaptive decoding ([Results 
JSON](enhanced-decode-results.json))
* [Deep Decode](deep-decode.md) — Third-tier deep decoding pipeline ([Results 
JSON](deep-decode-results.json))

## Protocol Reference
* [Protocol Data Provenance](protocol-data-provenance.md) — Origin and structure of JS8 protocol 
definitions

## DSP & Decoder Validation Reports

### Acquisition & Timing
* [Candidate Acquisition Validation](candidate-acquisition-validation.md)
* [Coarse Timing Bias Validation](coarse-timing-bias-validation.md)
* [Second Fine Timing Validation](second-fine-timing-validation.md)
* [Demodulation Window Validation](demodulation-window-validation.md)

### Carrier, Phase & Symbol Tracking
* [Coherent Costas Validation](coherent-costas-validation.md)
* [Coherent Sequence Validation](coherent-sequence-validation.md)
* [Symbol Tracking Validation](symbol-tracking-validation.md)

### Soft Demapping & LDPC Decoding
* [Soft Likelihood Validation](soft-likelihood-validation.md)
* [Iterative Demapping Validation](iterative-demapping-validation.md)
* [LDPC Damping Validation](ldpc-damping-validation.md)
* [Last-Try Decode Validation](last-try-decode-validation.md)

### Successive Interference Cancellation (SIC)
* [Sample-Accurate SIC Validation](sample-accurate-sic-validation.md)
* [Alternate SIC Validation](alternate-sic-validation.md)
* [SIC Filter Length Validation](sic-filter-length-validation.md)

