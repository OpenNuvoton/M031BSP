## FreeRTOS Third-Party Component Description (for SCA / SBOM)

### 1) Component Identity

- Component name: FreeRTOS
- Component type: library
- Supplier: FreeRTOS Project / Amazon
- Version: 10.4.3
- License: MIT
- Evidence path: ThirdParty/FreeRTOS

### 2) Evidence for Version and License

Version Evidence:

ThirdParty/FreeRTOS/Source/include/task.h

#define tskKERNEL_VERSION_NUMBER "V10.4.3"

License Evidence:

ThirdParty/FreeRTOS/Source/include/task.h

MIT License

### 3) Upstream Information

Repository:
https://github.com/FreeRTOS/FreeRTOS-Kernel

Version:
10.4.3

The BSP import commit `889f298a9665dfb30533ca437600113487b12c5a`
describes porting FreeRTOS V2020.12. On 2026-12-14, all 83
`ThirdParty/FreeRTOS/Source` files also present in the upstream
[`V10.4.3` tag](https://github.com/FreeRTOS/FreeRTOS-Kernel/tree/V10.4.3)
matched after CRLF-to-LF normalization. The only additional source-tree
file, `portable/MemMang/heap2.c`, is empty. The matching upstream tag points
to commit `9c048e0c71ee43630394981a86f5265bc57131e4`. The comparison
does not establish the upstream origin of files outside `Source`.

The corresponding [NVD CPE dictionary entry](https://nvd.nist.gov/products/cpe/detail/F13E7692-E5E7-4938-9BE5-3BAECCF10869)
is `cpe:2.3:o:amazon:freertos:10.4.3:*:*:*:*:*:*:*`. The local source
matches the standard V10.4.3 tag, not the LTS Patch 1, 2, or 3 tags.

### 4) Suggested CycloneDX Field Mapping

type: library

name: FreeRTOS

version: 10.4.3

license: MIT

### 5) Compliance Notes

FreeRTOS is included in the Test Sample SBOM scope.

Version identification is based on task.h.

License identification is based on the FreeRTOS project MIT license.

The M031 device does not support TrustZone. The supplied GCC, IAR, KEIL,
and VSCode FreeRTOS sample projects use ARM_CM0 ports. This is not a
blanket assessment for other MPU or TrustZone ports distributed in the BSP,
nor an approved PSIRT/VEX decision. Vulnerability scanning of the final
candidate and release approval remain pending.
