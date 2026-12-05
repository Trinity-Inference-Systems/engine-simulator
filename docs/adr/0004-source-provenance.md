# ADR 0004: Source provenance

Status: accepted, 2026-12-05

## Context

Engine parameters come from hundreds of documents of uneven quality: manufacturer manuals in
several generations, scans, third-party copies, papers. The same model name covers many
configurations. Units vary between documents and within them. Research is partly done by
language models, which can produce plausible citations and values that do not exist.

## Decision

A source database ([format](../../sources/README.md)) with:

- one record per document, created only after the document was opened, with a verbatim
  snippet as evidence
- facts that keep the source's units and precision, pinned to one engine variant, each with
  a page and a verbatim quote
- mechanical verification that the quote is on the stated page of the stored file and that
  the value is in the quote; scanned pages verified against the rendered page image
- conflicting values allowed, with exactly one marked canonical
- document files stored by content hash and kept out of version control

## Consequences

- Every fact costs a locating step and a quote. That cost is the point: a value that cannot
  be located does not enter the model.
- Facts from scanned pages need review of the rendered page and are counted separately.
- State after the first two research waves: 1561 facts across the three engines and their
  siblings. 1472 are verified mechanically against the quote, 55 were read from the rendered
  page because the text layer is unusable, and 34 carry no verification because the document
  could not be stored (the DT 466 operation and maintenance manual, read from a web copy, held at
  confidence C) [src:navistar-1171809r5-dt466-dt570-ht570-operation-maintenance-manual-2005].
  72 facts are derived from printed values by a stated derivation. Source errors met on the way
  are listed in [pitfalls](../pitfalls.md).
- A fresh clone validates its records but must download the documents again before facts
  can be verified.
