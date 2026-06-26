# Course Tree — mini-smart-instrument-hart-ff

## Prerequisite Knowledge Dependencies

`
                        ┌─────────────────────────┐
                        │  Control Theory Basics   │
                        │  (PID, feedback, Laplace) │
                        └────────────┬────────────┘
                                     │
              ┌──────────────────────┼──────────────────────┐
              │                      │                      │
    ┌─────────▼──────────┐  ┌───────▼───────┐  ┌──────────▼──────────┐
    │  Instrument Basics  │  │  Digital Comm │  │  Process Knowledge  │
    │  (4-20mA, sensors)  │  │  (RS-485,UART)│  │  (flow, level, pH)  │
    └─────────┬──────────┘  └───────┬───────┘  └──────────┬──────────┘
              │                      │                      │
              └──────────────────────┼──────────────────────┘
                                     │
                    ┌────────────────▼────────────────┐
                    │   THIS MODULE                   │
                    │   mini-smart-instrument-hart-ff │
                    └────────────────┬────────────────┘
                                     │
     ┌───────────────────────────────┼───────────────────────────────┐
     │                               │                               │
┌────▼──────────┐          ┌────────▼────────┐          ┌───────────▼───────┐
│ HART Protocol │          │ Foundation FF   │          │ Device Diagnostics │
│ (this module) │          │ (this module)   │          │ (this module)      │
└────┬──────────┘          └────────┬────────┘          └───────────┬───────┘
     │                               │                               │
     │    ┌──────────────────────────┼──────────────────────────┐    │
     │    │                          │                          │    │
┌────▼────▼──┐  ┌────────────┐  ┌───▼──────────┐  ┌───────────▼────▼────┐
│ HART Frame │  │ HART Cmds  │  │  FF Blocks   │  │  Instrument         │
│ Encode/    │  │ (0,1,2,3,  │  │  AI,AO,PID,  │  │  Diagnostics        │
│ Decode     │  │  9,12,13,  │  │  CS,LLAG,etc │  │  (NE107,Welford)    │
└────────────┘  │  35,40,41, │  └──────────────┘  └────────────────────┘
                │  45,46,48) │
                └────────────┘
`

## Learning Path

### Phase 1: Instrument Fundamentals (L1/L2)
1. Smart instrument data model (smart_instrument.h)
2. Engineering units and range configuration
3. 4-20 mA output chain: eng_to_percent → percent_to_ma
4. Device identity, tags, dates, messages

### Phase 2: HART Protocol (L1/L3)
5. HART physical layer: Bell 202 FSK, 1200 bps
6. Frame structure: preamble, delimiter, address, command, checksum
7. Frame encoding/decoding to wire format
8. Universal commands (0-48) and command dispatching

### Phase 3: Foundation Fieldbus (L1/L2/L3)
9. FF physical layer: H1 31.25 kbit/s, Manchester encoding
10. Block model: Resource, Transducer, Function blocks
11. Block modes: OOS→IMAN→LO→MAN→AUTO→CAS→RCAS→ROUT
12. LAS scheduling: macrocycle, compel data, pass token
13. VCR types: Publisher/Subscriber, Client/Server

### Phase 4: Transducer Blocks (L1/L6)
14. Pressure TB: sensor calibration, zero/gain trim
15. Temperature TB: RTD (Callendar-Van Dusen) and TC (NIST ITS-90)
16. Valve positioner TB: travel computation
17. Flow TB: technology types, density compensation
18. Level TB: tank geometry volume calculation

### Phase 5: Diagnostics & Calibration (L5/L6/L8)
19. NAMUR NE107 diagnosis: Failure/Check/OutOfSpec/Maintenance
20. Online statistics: Welford algorithm for mean/variance
21. Loop integrity monitoring
22. Impulse line blockage detection
23. Valve positioner diagnostics
24. Calibration: 5-point procedure, hysteresis, linearity

### Phase 6: Advanced Topics (L7/L8/L9)
25. FDT/DTM device integration
26. Predictive maintenance with degradation tracking
27. WirelessHART and HART-IP concepts
28. Industry 4.0 smart sensor architectures

## Downstream Modules

This module feeds into:

| Downstream Module | What It Uses |
|-------------------|-------------|
| mini-pid-control-engineering | PID block algorithm, process models |
| mini-plc-iec61131-fundamentals | HART/FF communication concepts |
| mini-siemens-plc-engineering | Field instrument configuration |
| mini-dcs-architecture-application | Smart instrument integration |
| mini-scada-hmi-engineering | Instrument data acquisition |
| mini-industrial-communication-protocol | HART/FF protocol details |
| mini-safety-instrumented-system | NE43/NE107 for safety loops |
| mini-advanced-process-control-apc | FF block execution model |
| mini-industrial-mpc-implementation | Process models from instrument data |
