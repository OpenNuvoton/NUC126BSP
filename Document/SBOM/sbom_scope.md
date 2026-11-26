# Introduction

The MCU BSP SBOM package consists of two CycloneDX SBOM files: a Product SBOM and a Test Sample SBOM. The Product SBOM includes components that are included in, linked with, deployed to, or reasonably expected to be integrated into the final product firmware/software. The Test Sample SBOM includes components used only for examples, demonstrations, validation, or testing and not included in the product runtime unless explicitly integrated by the user.

# Product SBOM

Used for CRA compliance, product vulnerability management, and customer product integration risk assessment.

## Scope
Drivers, middleware, libraries, startup code, boot code, binaries, and source components that are compiled, linked, flashed, deployed, or reasonably expected to be integrated into the product by customers.

## Evidence
.
└── Library
    ├── CMSIS
    ├── Device
    ├── SmartcardLib
    └── StdDriver

# Test Sample SBOM

Used for transparent disclosure and internal/customer evaluation, but labeled as non-product runtime dependency.

## Scope
Sample code, demo projects, host-side test tools, sample validation scripts, and test harnesses.

## Evidence
.
├── SampleCode
│   ├── CardReader
│   ├── Hard_Fault_Sample
│   ├── ISP
│   ├── RegBased
│   ├── Semihost
│   ├── StdDriver
│   └── Template
└── Utilities
    └── HIDTransferTest
