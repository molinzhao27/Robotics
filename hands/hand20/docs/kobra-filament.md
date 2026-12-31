# White PETG for HAND20 R120 L8 · Kobra X

**Buy one [eSUN PETG+ White](https://www.esun3d.com/petg-pro-product) spool, 1.75 mm, 1 kg.** Select White (`#F6F6F6`) on the product page (colour identifier; no separate catalogue number verified). Choose a wound spool for the [Kobra X](https://store.anycubic.com/products/kobra-x).

**All print packages remain under physical hold until the spool and process are verified.** The [eSUN PETG+ data sheet, p. 3](https://www.esun3d.com/media/esun/catalog/certification/product/PETG/PETG_-TDS-en.pdf#page=3) lists PEI, a `0.4 mm` nozzle, `230–250 °C` extrusion, a `75–90 °C` bed, and speeds up to `250 mm/s`. The embedded `230 / 75 °C` temperatures sit at the lower end of eSUN's range (whereas the [Anycubic PETG](https://store.anycubic.com/products/petg-filament) named in the files specifies a `60–70 °C` bed; its [data sheet, p. 2](https://cdn.shopify.com/s/files/1/0698/1235/5357/files/ANYCUBIC_TDS_PETG_V3.0.pdf?v=1757584046#page=2) lists `0.96` flow and a `12 mm³/s` ceiling).

## Embedded settings in the seven approved passive `.3mf` projects

| Setting | Embedded value |
| --- | --- |
| Hardware | `0.4 mm` hardened steel, textured PEI, `1.75 mm` PETG |
| Nozzle / bed | `230 / 75 °C` first and later layers |
| First layer | `0.20 mm` high × `0.42 mm` wide, `50 mm/s` lines, `100 mm/s` infill |
| Later layers | `0.20 mm` including palm, `0.16 mm` on full tips and wrist |
| Targets (`mm/s`) | Outer / inner walls `200 / 300`, bridges `30`; sparse infill `350` on palm, tips, and wrist, `300` elsewhere |
| Extrusion | Flow `0.96`, first-layer multiplier `1.00`, cap `8 mm³/s`, pressure advance `0.04` |
| Part fan | Off for layers `1–3`, normal `30–50%`, overhangs `90%` |

Some speed targets exceed `250 mm/s` before flow limiting (actual speeds are unverified), and the `30%` fan minimum falls below both eSUN's data sheet (`100%`) and [eSUN's practical range of `50–100%`](https://www.esun3d.com/wiki/petg-printing-troubleshooting).

## External optional eSUN process trial (Plate 0 copy first, not a released profile)

This 7-project eSUN process trial is an **external optional supplement for external testing only — never a released print profile**. Start with the Kobra X **gauge first** on a copy of Plate 0 (`Gauge` + `I3`, leaving archived `.3mf` files untouched). Do **not** mix trial and stock kits, and do **not** treat either trial or stock projects as cleared production prints:

1. Check the spool label (`75 °C` bed fits eSUN PETG+ on paper vs `60–70 °C` Anycubic PETG). Dry at `60 °C` for more than `8` hours per eSUN. Confirm clean, dry textured PEI ([Anycubic](https://wiki.anycubic.com/en/general-knowledge/anycubic-build-plates-overview) suggests a thin release layer of suitable glue for PETG). Let the plate cool before removal.
2. **Trial settings (external copy of Plate 0 first):** `240 °C` nozzle and `75 °C` bed throughout; `50 mm/s` for both first-layer speeds; cap later extrusion at `<= 80 mm/s` while retaining slower features, `30 mm/s` bridges, and the `8 mm³/s` cap; [fan off on layer 1](https://www.esun3d.com/wiki/common-slicer-software), then `50%` normal and `90%` for overhangs. Calibrate flow ratio and pressure advance for the actual spool.
3. **Re-slice and inspect every changed project.** Prior offline toolpath checks cover unchanged settings only. Preserve scale, placement, brims, and Plate 4's Arachne walls.
4. Check the gauge's `6.8 mm` slot, `3.4 mm` bore, and `5.7 mm` nut pocket across flats. The `6 mm` `DIN 433` washer must drop flat into `I3`'s `6.2 mm` seat. Dry-fit `I3` with the full index tip before deciding on any remaining plate. Reject lifting, gaps, weak bonds, or binding; inspect `T2`'s roof, ledges, and axle exits when evaluating Plate 4.

**Unpowered external dry-fit only; all trials and covers remain unqualified.** Move the thumb first with fingers straight, then curl the fingers, and stop at first touch or resistance. No forced poses, motor operation, or load tests.
