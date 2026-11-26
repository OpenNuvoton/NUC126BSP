# CMSIS Third-Party Component Description (for SCA / SBOM)

This document provides SBOM-ready metadata for the vendored Arm CMSIS component under `Library/CMSIS`.

## 1) Component Identity

- Component name (`name`): `CMSIS`
- Component type (`type`): `library`
- Manufacturer (`manufacturer.name`): `Arm Limited`
- Supplier (`supplier.name`): `Arm Limited`
- Version: `4.5.0`
- License: `BSD-3-Clause` (SPDX; CMSIS-Core and CMSIS-DSP headers carry BSD-3-Clause; `Library/CMSIS/Driver` headers carry `Zlib`; see `Library/CMSIS/CMSIS_END_USER_LICENCE_AGREEMENT.rtf` and `Library/CMSIS/DAP/CMSIS-DAP EULA.pdf`)
- Evidence path: `Library/CMSIS`
- Included top-level paths: `DAP`, `DSP_Lib`, `Documentation`, `Driver`, `Include`, `Lib`, `SVD`

## 2) Evidence for Version and License

Primary evidence in this repository:

- `Library/CMSIS/Documentation/General/html/index.html`
  - Reports `CMSIS Version 4.5.0`
- `Library/CMSIS/Documentation/General/html/_c_m_revision_history.html`
  - Lists release `4.5.0` containing CMSIS-CORE 4.30.0, CMSIS-DAP 1.1.0, CMSIS-Driver 2.04.0, CMSIS-DSP 1.4.7, CMSIS-PACK 1.4.1, CMSIS-RTOS RTX 4.80.0, CMSIS-SVD 1.3.1
- `Library/CMSIS/Include/core_cm0.h`
  - Header defines `@version V4.30`, `__CM0_CMSIS_VERSION_MAIN` (`0x04U`) and `__CM0_CMSIS_VERSION_SUB` (`0x1EU`), and carries the BSD-3-Clause license header
- `Library/CMSIS/Documentation/DSP/html/index.html` and `Library/CMSIS/Include/arm_math.h`
  - Reports CMSIS-DSP `Version 1.4.7` (`arm_math.h` carries the BSD-3-Clause license header); includes prebuilt `Library/CMSIS/Lib/ARM/arm_cortexM0l_math.lib`
- `Library/CMSIS/CMSIS_END_USER_LICENCE_AGREEMENT.rtf`
  - Confirms Arm CMSIS deliverables licensing terms

## 3) License Handling Guidance

For CycloneDX output, use SPDX license ID directly:

- `licenses[0].license.id = BSD-3-Clause`

Also preserve upstream copyright and license headers in vendored source files.

## 4) Suggested CycloneDX Field Mapping

Recommended component fields:

- `type`: `library`
- `name`: `CMSIS`
- `version`: `4.5.0`
- `scope`: `required`
- `author`: `Arm Limited`
- `manufacturer.name`: `Arm Limited`
- `supplier.name`: `Arm Limited`
- `description`: `Arm CMSIS v4.5.0 vendored in Library/CMSIS, including CMSIS-Core 4.30.0, CMSIS-DSP 1.4.7 (DSP_Lib and Lib/ARM/arm_cortexM0l_math.lib), CMSIS-Driver 2.04.0, CMSIS-DAP 1.1.0, CMSIS-SVD 1.3.1, and documentation.`
- `licenses[0].license.id`: `BSD-3-Clause`
- `properties`:
  - `src_path = Library/CMSIS`
  - `integration = vendored_source`
  - `cmsis_included_top_level_paths = DAP; DSP_Lib; Documentation; Driver; Include; Lib; SVD`
  - `cmsis_package_version = 4.5.0`
  - `cmsis_core_version = 4.30.0`
  - `cmsis_dsp_version = 1.4.7`
  - `bsp:component-origin = third-party`
  - `bsp:component-source = Arm CMSIS`
  - `bsp:evidence-file = Document/SBOM/components/ProductView/sca_cmsis.json`
  - `bsp:evidence-path = Library/CMSIS`
  - `bsp:version-evidence = Library/CMSIS/Documentation/General/html/index.html; Library/CMSIS/Documentation/General/html/_c_m_revision_history.html; Library/CMSIS/Include/core_cm0.h; Library/CMSIS/Documentation/DSP/html/index.html`

## 5) Suggested BOM-Ref and purl

Suggested values:

- `bom-ref`: `pkg:generic/cmsis@4.5.0?source=vendored&path=Library/CMSIS`
- `purl`: `pkg:generic/cmsis@4.5.0`
