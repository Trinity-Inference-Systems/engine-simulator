# Source database

Every number in this project traces to a document. `sources/` catalogs the documents.
`data/engines/<engine>/facts/` holds values taken from them; each value carries its page
and a verbatim quote, and `srcdb verify` checks the quote against the stored file.

## Layout

| Path | In git | Content |
|---|---|---|
| `sources/records/<id>.toml` | yes | One record per document |
| `sources/blobs/<sha256>.<ext>` | no | Document files, named by content hash |
| `sources/text/<sha256>.<mode>.txt` | no | Extracted text cache, pages separated by form feeds; `flow` is reading order, `layout` keeps table rows on one line |
| `sources/scratch/` | no | Downloads in progress, rendered page images |
| `sources/catalog.sqlite` | no | Built index with full-text search over pages |
| `data/engines/registry.toml` | yes | Engine ids and their variants |
| `data/engines/<engine>/facts/<topic>.toml` | yes | Extracted values |

Document files and everything derived from them stay out of git. A record's `url` and
`blob` hash identify the exact file.

## Commands

```
uv run srcdb add <file>              store a document; prints the blob, blob_ext and pages lines for its record
uv run srcdb find <id> <text>        pages of a stored document that contain the text, matched the way verify matches quotes
uv run srcdb render <id> <page>      write a PNG of one PDF page to sources/scratch/ and print its path
uv run srcdb search <query>          full-text search over all stored pages (run build first)
uv run srcdb validate [--strict]     check the registry, records and facts against this schema
uv run srcdb verify [--strict]       check quoted facts and record evidence against the stored files
uv run srcdb build                   write sources/catalog.sqlite
uv run srcdb cite-check <path>...    check [src:<id>] citations and relative links in Markdown files
```

Without `--strict`, a record whose file is not stored locally is a warning and its facts
are skipped; with `--strict` both are errors. `validate --strict` also fails on an engine
marked `selected` that has no variants.

## Source records

One file per document at `sources/records/<id>.toml`. The file stem is the id: lowercase
letters, digits and single hyphens, at most 80 characters, built from publisher, document
number or topic, and year where it disambiguates (`acme-sm100-service-manual`).

| Key | Type | Required | Meaning |
|---|---|---|---|
| `id` | string | yes | Equals the file stem |
| `title` | string | yes | Title as printed |
| `publisher` | string | yes | Organisation that issued it; journal or university for papers and theses |
| `kind` | enum | yes | Document type, listed below |
| `engines` | array | yes | Engine ids from the registry; empty for documents not tied to one engine |
| `topics` | array | yes | One or more topics, listed below |
| `url` | string | yes | URL of the document itself; empty only when `access = "offline"` |
| `retrieved` | date | yes | Day the URL was last opened, as an unquoted TOML date |
| `access` | enum | yes | How the copy at `url` is obtained, listed below |
| `fetched` | bool | yes | True only if the document content itself was opened at `url` |
| `evidence` | string | yes | Verbatim snippet from the opened document, at most 300 characters, with `...` marking omitted text; empty when `fetched = false`. Once the file is stored, `srcdb verify` checks every fragment against it |
| `evidence_verification` | enum | no | `quote` (default): `srcdb verify` checks the evidence against the stored file's text. `visual`: the stored file's text layer is unusable (garbled fonts), the evidence was read from the page image, and `verify` lists the record for review instead |
| `authors` | array | no | Author names |
| `doc_number` | string | no | Publisher's document or bulletin number |
| `published` | string | no | `YYYY`, `YYYY-MM` or `YYYY-MM-DD` |
| `landing_url` | string | no | Page that links to the document |
| `archive_url` | string | no | Archived copy |
| `doi` | string | no | Digital object identifier |
| `license` | string | no | Licence stated by the document or dataset |
| `pages` | integer | no | Page count |
| `blob` | string | no | `sha256:<64 hex digits>` of the stored file |
| `blob_ext` | string | with `blob` | `pdf`, `html`, `md`, `txt`, `csv`, `json`, `yaml`, `zip`, `mat` or `xlsx` |
| `variants` | array | no | Engine configurations the document covers, free text |
| `notes` | string | no | Coverage, caveats, what blocked access |

Unknown keys are rejected.

`kind`: `service-manual`, `troubleshooting-manual`, `operators-manual`, `parts-catalog`,
`application-guide`, `spec-sheet`, `performance-data`, `wiring-diagram`, `service-bulletin`,
`obd-summary`, `training-material`, `military-tm`, `datasheet`, `standard`,
`regulatory-filing`, `patent`, `textbook`, `paper`, `thesis`, `report`, `dataset`,
`software`, `web-page`, `forum-post`.

`topics`: `geometry`, `performance`, `energy-balance`, `air-system`, `turbocharger`,
`fuel-system`, `combustion`, `emissions`, `aftertreatment`, `lube`, `cooling`, `sensors`,
`wiring`, `ecu`, `datalink`, `dtc`, `diagnostics`, `maintenance`, `fluids`, `wear-limits`,
`reliability`, `degradation`, `duty-cycle`, `modeling`, `validation-data`, `numerics`,
`population`.

`access`:

| Value | Meaning |
|---|---|
| `open` | No login or payment, hosted by the publisher, manufacturer, a government, a university or a standards body |
| `free-registration` | A free account is required |
| `paywalled` | Payment or a subscription is required |
| `unofficial-mirror` | Freely downloadable from a third party: manual aggregators, forums, file hosts |
| `offline` | Not on the web |

Example:

```toml
id = "acme-sm100-service-manual"
title = "Model 100 Engine Service Manual"
publisher = "Acme Engine Company"
doc_number = "SM100"
published = "2004"
kind = "service-manual"
engines = ["acme-100"]
topics = ["geometry", "lube", "cooling", "maintenance"]
url = "https://example.com/manuals/sm100.pdf"
retrieved = 2026-12-05
access = "open"
fetched = true
evidence = "Model 100 Engine Service Manual SM100 Section 1 General Information"
pages = 412
variants = ["2004 250 hp, electronic unit injection"]
notes = "Complete manual. Sensor resistance tables in section 2; no wiring diagrams."
```

## Facts

Fact files live at `data/engines/<engine>/facts/<topic>.toml` and contain only `[[fact]]`
tables.

| Key | Type | Required | Meaning |
|---|---|---|---|
| `key` | string | yes | Dotted lowercase name, for example `geometry.bore` or `sensor.coolant_temp.resistance_table` |
| `variant` | string | yes | Variant id listed for the engine in the registry |
| `value` | number, string, bool, array, or array of rows | yes | The value exactly as printed |
| `unit` | string | scalars and flat arrays | Unit from the list below |
| `columns` | array | tables | Column names |
| `units` | array | tables | One unit per column |
| `pressure_ref` | enum | with any pressure unit | `absolute`, `gauge` or `differential` |
| `source` | string | yes | Source record id; the record must list this engine |
| `page` | integer | unless `verification = "none"` | 1-based index of the page in the file (not the printed folio), as `srcdb find` prints it |
| `locator` | string | yes | Where a reader finds it: printed page, section, table or figure |
| `quote` | string | unless `verification = "none"` | Verbatim text containing the value, at most 600 characters, from one page |
| `confidence` | enum | yes | `A`, `B`, `C` or `D`, defined below |
| `verification` | enum | yes | `quote`, `visual` or `none`, defined below |
| `condition` | string | no | Operating point or circumstance the value holds for |
| `derived` | bool | no | True when the value follows from the quote but is not printed in it |
| `derivation` | string | with `derived = true` | How the value follows from the quote |
| `canonical` | bool | no | Marks the fact to use when several disagree |
| `notes` | string | no | Anything a user of the value must know |

Rules:

- Values keep the source's own unit and precision. No conversion, no rounding. Conversion
  to SI happens in code, where it is tested.
- `pressure_ref` is mandatory for every pressure unit.
- Temperature differences use the `delta_*` units.
- The first segment of `key` is one of `general`, `geometry`, `rating`, `air`, `fuel`,
  `combustion`, `lube`, `cooling`, `aftertreatment`, `sensor`, `ecu`, `datalink`,
  `maintenance`, `limit`, `reliability`.
- Every fact is pinned to one variant. A value printed for a sibling configuration is
  recorded under that sibling, never borrowed.
- When facts share engine, variant, key and condition but differ in value or unit, exactly
  one of them is marked `canonical`. `D` facts are never canonical.

`verification`:

| Value | Meaning | `srcdb verify` checks |
|---|---|---|
| `quote` | The page has extractable text containing the quote | The quote is on the stated page, and the value is in the quote |
| `visual` | The page is a scan; the value was read from the rendered page image | Nothing; listed for review |
| `none` | No stored file | Nothing; confidence must be `C` or `D` |

Quote matching ignores case, whitespace and line breaks, ligatures, typographic quotes and
dashes, and degree-sign variants; a word hyphenated across a line break matches with or
without the hyphen. Spaces between two digits count: `1 200` does not match `1200`.

Value checks for `verification = "quote"`, skipped when `derived = true`:

| Value | Check |
|---|---|
| number | Printed in the quote with its sign. Recognised forms: `1200`, `1,200`, `1 200`, `1.5`, `0,5`, `.5`, `4-1/2`, `3/8`, `1.2e-3` |
| string | Contained in the quote, matched like the quote itself |
| bool | Not checked |
| flat array | Every element is in the quote |
| table | Every cell of at least one row is in the quote, and every numeric cell is on the stated page or the next one |

`verify` also warns when a fact's unit appears in neither the quote nor the page.

`confidence`:

| Class | Meaning |
|---|---|
| `A` | Manufacturer's document for this exact variant |
| `B` | Peer-reviewed or government measurement on this variant |
| `C` | Manufacturer's document for a sibling variant, or a reputable secondary source |
| `D` | Unofficial or unverified |

Units:

| Quantity | Units |
|---|---|
| Dimensionless and text | `1`, `ratio`, `percent`, `ppm`, `count`, `text`, `bool` |
| Length, area | `um`, `mm`, `cm`, `m`, `km`, `in`, `ft`, `mi`, `mm2`, `cm2`, `m2`, `in2` |
| Volume | `mL`, `cm3`, `L`, `m3`, `in3`, `qt_us`, `gal_us` |
| Mass | `mg`, `g`, `kg`, `oz`, `lb` |
| Time | `ms`, `s`, `min`, `h`, `day`, `month`, `year` |
| Angle | `deg`, `deg_crank`, `rad` |
| Speed | `rpm`, `rad_per_s`, `m_per_s`, `ft_per_min`, `km_per_h`, `mph` |
| Force, torque | `N`, `kN`, `lbf`, `N_m`, `lbf_ft`, `lbf_in` |
| Moment of inertia | `kg_m2` |
| Power, heat rate | `W`, `kW`, `hp`, `PS`, `BTU_per_min`, `BTU_per_h` |
| Energy | `J`, `kJ`, `MJ`, `kWh`, `BTU`, `kJ_per_kg`, `MJ_per_kg`, `BTU_per_lb` |
| Pressure | `Pa`, `kPa`, `MPa`, `bar`, `mbar`, `psi`, `inHg`, `inH2O`, `mmHg` |
| Temperature | `degC`, `degF`, `K`, `delta_degC`, `delta_degF`, `delta_K` |
| Mass flow | `g_per_s`, `kg_per_s`, `kg_per_min`, `kg_per_h`, `lb_per_min`, `lb_per_h`, `mg_per_stroke` |
| Volume flow | `mm3_per_stroke`, `L_per_min`, `L_per_h`, `gal_us_per_min`, `gal_us_per_h`, `m3_per_s`, `m3_per_min`, `m3_per_h`, `cfm` |
| Specific consumption and emissions | `g_per_kWh`, `g_per_hp_h`, `lb_per_hp_h` |
| Fuel economy | `mpg_us`, `L_per_100km` |
| Fluid properties | `kg_per_m3`, `g_per_cm3`, `cSt`, `cP`, `mg_KOH_per_g`, `percent_mass`, `percent_vol` |
| Electrical | `mV`, `V`, `mA`, `A`, `ohm`, `kohm`, `Mohm`, `nF`, `uF`, `Hz`, `kHz` |
| Data | `bit`, `byte`, `bit_per_s`, `kbit_per_s` |

Examples:

```toml
[[fact]]
key = "geometry.bore"
variant = "acme-100-2004-250hp"
value = 107
unit = "mm"
source = "acme-sm100-service-manual"
page = 14
locator = "p. 1-6, General Specifications"
quote = "Bore 107 mm [4.21 in]"
confidence = "A"
verification = "quote"

[[fact]]
key = "sensor.coolant_temp.resistance_table"
variant = "acme-100-2004-250hp"
columns = ["temperature", "resistance"]
units = ["degC", "ohm"]
value = [[0, 5000], [25, 2000], [100, 180]]
source = "acme-sm100-service-manual"
page = 96
locator = "p. 2-31, Table 2-4"
quote = "25 2000"
confidence = "A"
verification = "quote"
```

## Citations

Markdown under `docs/` cites a record as `[src:<id>]`, optionally with a place:
`[src:<id> p.14]`. `srcdb cite-check` fails on an id without a record and on a relative
link to a missing file.
