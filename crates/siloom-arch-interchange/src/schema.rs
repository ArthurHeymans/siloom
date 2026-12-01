//! Verified CHIPS Alliance FPGA Interchange Format Cap'n Proto wire layout constants.
//!
//! All `(data_words, ptr_words)` sizes, scalar element indices (`U32`, `U16`, `BIT`),
//! pointer indices (`PTR`), and union discriminant tags match `capnpc-capnp` 1.5.0
//! output on upstream `chipsalliance/fpga-interchange-schema` commit
//! `c985b4648e66414b250261c1ba4cbe45a2971b1c`.

/// Upstream `DeviceResources.capnp` struct layouts and enum values.
pub mod device_resources {
    // Device: (0, 19)
    pub const DEVICE_DATA_WORDS: u16 = 0;
    pub const DEVICE_PTR_WORDS: u16 = 19;
    pub const DEVICE_PTR_NAME: usize = 0;
    pub const DEVICE_PTR_STR_LIST: usize = 1;
    pub const DEVICE_PTR_SITE_TYPE_LIST: usize = 2;
    pub const DEVICE_PTR_TILE_TYPE_LIST: usize = 3;
    pub const DEVICE_PTR_TILE_LIST: usize = 4;
    pub const DEVICE_PTR_WIRES: usize = 5;
    pub const DEVICE_PTR_NODES: usize = 6;
    pub const DEVICE_PTR_PRIM_LIBS: usize = 7;
    pub const DEVICE_PTR_EXCEPTION_MAP: usize = 8;
    pub const DEVICE_PTR_CELL_BEL_MAP: usize = 9;
    pub const DEVICE_PTR_CELL_INVERSIONS: usize = 10;
    pub const DEVICE_PTR_PACKAGES: usize = 11;
    pub const DEVICE_PTR_CONSTANTS: usize = 12;
    pub const DEVICE_PTR_CONSTRAINTS: usize = 13;
    pub const DEVICE_PTR_LUT_DEFINITIONS: usize = 14;
    pub const DEVICE_PTR_PARAMETER_DEFS: usize = 15;
    pub const DEVICE_PTR_WIRE_TYPES: usize = 16;
    pub const DEVICE_PTR_PIP_TIMINGS: usize = 17;
    pub const DEVICE_PTR_NODE_TIMINGS: usize = 18;

    // SiteType: (1, 6)
    pub const SITE_TYPE_DATA_WORDS: u16 = 1;
    pub const SITE_TYPE_PTR_WORDS: u16 = 6;
    pub const SITE_TYPE_U32_NAME: usize = 0;
    pub const SITE_TYPE_U32_LAST_INPUT: usize = 1;
    pub const SITE_TYPE_PTR_BEL_PINS: usize = 0;
    pub const SITE_TYPE_PTR_PINS: usize = 1;
    pub const SITE_TYPE_PTR_BELS: usize = 2;
    pub const SITE_TYPE_PTR_SITE_PIPS: usize = 3;
    pub const SITE_TYPE_PTR_SITE_WIRES: usize = 4;
    pub const SITE_TYPE_PTR_ALT_SITE_TYPES: usize = 5;

    // SiteTypeInTileType: (1, 2)
    pub const SITE_IN_TILE_DATA_WORDS: u16 = 1;
    pub const SITE_IN_TILE_PTR_WORDS: u16 = 2;
    pub const SITE_IN_TILE_U32_PRIMARY_TYPE: usize = 0;
    pub const SITE_IN_TILE_PTR_PRIMARY_PINS_TO_TILE_WIRES: usize = 0;
    pub const SITE_IN_TILE_PTR_ALT_PINS_TO_PRIMARY_PINS: usize = 1;

    // TileType: (1, 4)
    pub const TILE_TYPE_DATA_WORDS: u16 = 1;
    pub const TILE_TYPE_PTR_WORDS: u16 = 4;
    pub const TILE_TYPE_U32_NAME: usize = 0;
    pub const TILE_TYPE_PTR_SITE_TYPES: usize = 0;
    pub const TILE_TYPE_PTR_WIRES: usize = 1;
    pub const TILE_TYPE_PTR_PIPS: usize = 2;
    pub const TILE_TYPE_PTR_CONSTANTS: usize = 3;

    // BEL: (2, 2)
    pub const BEL_DATA_WORDS: u16 = 2;
    pub const BEL_PTR_WORDS: u16 = 2;
    pub const BEL_U32_NAME: usize = 0;
    pub const BEL_U32_TYPE: usize = 1;
    pub const BEL_U16_CATEGORY: usize = 4;
    pub const BEL_U16_INVERTING_TAG: usize = 5;
    pub const BEL_PTR_PINS: usize = 0;
    pub const BEL_PTR_INVERTER: usize = 1;
    pub const BEL_CAT_LOGIC: u16 = 0;
    pub const BEL_CAT_ROUTING: u16 = 1;
    pub const BEL_CAT_SITE_PORT: u16 = 2;

    // BELPin: (2, 0)
    pub const BEL_PIN_DATA_WORDS: u16 = 2;
    pub const BEL_PIN_PTR_WORDS: u16 = 0;
    pub const BEL_PIN_U32_NAME: usize = 0;
    pub const BEL_PIN_U16_DIR: usize = 2;
    pub const BEL_PIN_U32_BEL: usize = 2;

    // SiteWire: (1, 1)
    pub const SITE_WIRE_DATA_WORDS: u16 = 1;
    pub const SITE_WIRE_PTR_WORDS: u16 = 1;
    pub const SITE_WIRE_U32_NAME: usize = 0;
    pub const SITE_WIRE_PTR_PINS: usize = 0;

    // SitePIP: (1, 1)
    pub const SITE_PIP_DATA_WORDS: u16 = 1;
    pub const SITE_PIP_PTR_WORDS: u16 = 1;
    pub const SITE_PIP_U32_INPIN: usize = 0;
    pub const SITE_PIP_U32_OUTPIN: usize = 1;
    pub const SITE_PIP_PTR_DELAY: usize = 0;

    // SitePin: (2, 2)
    pub const SITE_PIN_DATA_WORDS: u16 = 2;
    pub const SITE_PIN_PTR_WORDS: u16 = 2;
    pub const SITE_PIN_U32_NAME: usize = 0;
    pub const SITE_PIN_U16_DIR: usize = 2;
    pub const SITE_PIN_U32_BELPIN: usize = 2;
    pub const SITE_PIN_U16_MODEL_TAG: usize = 3;
    pub const SITE_PIN_PTR_MODEL: usize = 0;
    pub const SITE_PIN_PTR_DELAY: usize = 1;

    // Site: (1, 0)
    pub const SITE_DATA_WORDS: u16 = 1;
    pub const SITE_PTR_WORDS: u16 = 0;
    pub const SITE_U32_NAME: usize = 0;
    pub const SITE_U32_TYPE: usize = 1;

    // Tile: (2, 2)
    pub const TILE_DATA_WORDS: u16 = 2;
    pub const TILE_PTR_WORDS: u16 = 2;
    pub const TILE_U32_NAME: usize = 0;
    pub const TILE_U32_TYPE: usize = 1;
    pub const TILE_U16_ROW: usize = 4;
    pub const TILE_U16_COL: usize = 5;
    pub const TILE_PTR_SITES: usize = 0;
    pub const TILE_PTR_SUB_TILES_PREFICES: usize = 1;

    // Wire: (2, 0)
    pub const WIRE_DATA_WORDS: u16 = 2;
    pub const WIRE_PTR_WORDS: u16 = 0;
    pub const WIRE_U32_TILE: usize = 0;
    pub const WIRE_U32_WIRE: usize = 1;
    pub const WIRE_U32_TYPE: usize = 2;

    // Node: (1, 1)
    pub const NODE_DATA_WORDS: u16 = 1;
    pub const NODE_PTR_WORDS: u16 = 1;
    pub const NODE_U32_NODE_TIMING: usize = 0;
    pub const NODE_PTR_WIRES: usize = 0;

    // PIP: (3, 1)
    pub const PIP_DATA_WORDS: u16 = 3;
    pub const PIP_PTR_WORDS: u16 = 1;
    pub const PIP_U32_WIRE0: usize = 0;
    pub const PIP_U32_WIRE1: usize = 1;
    pub const PIP_BIT_DIRECTIONAL: usize = 64;
    pub const PIP_BIT_BUFFERED20: usize = 65;
    pub const PIP_BIT_BUFFERED21: usize = 66;
    pub const PIP_U16_PSEUDO_TAG: usize = 5;
    pub const PIP_TAG_CONVENTIONAL: u16 = 0;
    pub const PIP_TAG_PSEUDO_CELLS: u16 = 1;
    pub const PIP_U16_SUB_TILE: usize = 6;
    pub const PIP_U32_TIMING: usize = 4;
    pub const PIP_PTR_PSEUDO_CELLS: usize = 0;

    // WireConstantSources: (1, 1)
    pub const WIRE_CONST_DATA_WORDS: u16 = 1;
    pub const WIRE_CONST_PTR_WORDS: u16 = 1;
    pub const WIRE_CONST_U16_CONSTANT: usize = 0;
    pub const WIRE_CONST_PTR_WIRES: usize = 0;

    // Package: (1, 2)
    pub const PACKAGE_DATA_WORDS: u16 = 1;
    pub const PACKAGE_PTR_WORDS: u16 = 2;
    pub const PACKAGE_U32_NAME: usize = 0;
    pub const PACKAGE_PTR_PINS: usize = 0;
    pub const PACKAGE_PTR_GRADES: usize = 1;

    // Package.PackagePin: (2, 0)
    pub const PACKAGE_PIN_DATA_WORDS: u16 = 2;
    pub const PACKAGE_PIN_PTR_WORDS: u16 = 0;
    pub const PACKAGE_PIN_U32_NAME: usize = 0;
    pub const PACKAGE_PIN_U16_SITE_TAG: usize = 2;
    pub const PACKAGE_PIN_U16_BEL_TAG: usize = 3;
    pub const PACKAGE_PIN_U32_SITE: usize = 2;
    pub const PACKAGE_PIN_U32_BEL: usize = 3;

    // Package.Grade: (2, 0)
    pub const GRADE_DATA_WORDS: u16 = 2;
    pub const GRADE_PTR_WORDS: u16 = 0;
    pub const GRADE_U32_NAME: usize = 0;
    pub const GRADE_U32_SPEED_GRADE: usize = 1;
    pub const GRADE_U32_TEMP_GRADE: usize = 2;

    // CellBelMapping: (1, 3)
    pub const CELL_BEL_MAP_DATA_WORDS: u16 = 1;
    pub const CELL_BEL_MAP_PTR_WORDS: u16 = 3;
    pub const CELL_BEL_MAP_U32_CELL: usize = 0;
    pub const CELL_BEL_MAP_PTR_COMMON_PINS: usize = 0;
    pub const CELL_BEL_MAP_PTR_PARAMETER_PINS: usize = 1;
    pub const CELL_BEL_MAP_PTR_PINS_DELAY: usize = 2;

    // CommonCellBelPinMaps: (0, 2)
    pub const COMMON_PIN_MAPS_DATA_WORDS: u16 = 0;
    pub const COMMON_PIN_MAPS_PTR_WORDS: u16 = 2;
    pub const COMMON_PIN_MAPS_PTR_SITE_TYPES: usize = 0;
    pub const COMMON_PIN_MAPS_PTR_PINS: usize = 1;

    // SiteTypeBelEntry: (1, 1)
    pub const SITE_TYPE_BEL_ENTRY_DATA_WORDS: u16 = 1;
    pub const SITE_TYPE_BEL_ENTRY_PTR_WORDS: u16 = 1;
    pub const SITE_TYPE_BEL_ENTRY_U32_SITE_TYPE: usize = 0;
    pub const SITE_TYPE_BEL_ENTRY_PTR_BELS: usize = 0;

    // CellBelPinEntry: (1, 0)
    pub const CELL_BEL_PIN_ENTRY_DATA_WORDS: u16 = 1;
    pub const CELL_BEL_PIN_ENTRY_PTR_WORDS: u16 = 0;
    pub const CELL_BEL_PIN_ENTRY_U32_CELL_PIN: usize = 0;
    pub const CELL_BEL_PIN_ENTRY_U32_BEL_PIN: usize = 1;

    // ParameterCellBelPinMaps: (0, 2)
    pub const PARAM_PIN_MAPS_DATA_WORDS: u16 = 0;
    pub const PARAM_PIN_MAPS_PTR_WORDS: u16 = 2;
    pub const PARAM_PIN_MAPS_PTR_PARAM_SITE_TYPES: usize = 0;
    pub const PARAM_PIN_MAPS_PTR_PINS: usize = 1;

    // ParameterSiteTypeBelEntry: (1, 1)
    pub const PARAM_SITE_TYPE_BEL_DATA_WORDS: u16 = 1;
    pub const PARAM_SITE_TYPE_BEL_PTR_WORDS: u16 = 1;
    pub const PARAM_SITE_TYPE_BEL_U32_BEL: usize = 0;
    pub const PARAM_SITE_TYPE_BEL_U32_SITE_TYPE: usize = 1;
    pub const PARAM_SITE_TYPE_BEL_PTR_PARAMETER: usize = 0;

    // Constants: (4, 4)
    pub const CONSTANTS_DATA_WORDS: u16 = 4;
    pub const CONSTANTS_PTR_WORDS: u16 = 4;
    pub const CONSTANTS_U16_DEFAULT_BEST: usize = 0;
    pub const CONSTANTS_U16_GND_NET_NAME_TAG: usize = 1;
    pub const CONSTANTS_U32_GND_CELL_TYPE: usize = 1;
    pub const CONSTANTS_U32_GND_CELL_PIN: usize = 2;
    pub const CONSTANTS_U32_VCC_CELL_TYPE: usize = 3;
    pub const CONSTANTS_U32_VCC_CELL_PIN: usize = 4;
    pub const CONSTANTS_U32_GND_NET_NAME: usize = 5;
    pub const CONSTANTS_U16_VCC_NET_NAME_TAG: usize = 12;
    pub const CONSTANTS_U32_VCC_NET_NAME: usize = 7;
    pub const CONSTANTS_PTR_SITE_SOURCES: usize = 1;
    pub const CONSTANTS_PTR_NODE_SOURCES: usize = 2;

    // Constants.SiteConstantSource: (2, 0)
    pub const SITE_CONST_SRC_DATA_WORDS: u16 = 2;
    pub const SITE_CONST_SRC_PTR_WORDS: u16 = 0;
    pub const SITE_CONST_SRC_U32_SITE_TYPE: usize = 0;
    pub const SITE_CONST_SRC_U32_BEL: usize = 1;
    pub const SITE_CONST_SRC_U32_BEL_PIN: usize = 2;
    pub const SITE_CONST_SRC_U16_CONSTANT: usize = 6;

    // Constants.NodeConstantSource: (2, 0)
    pub const NODE_CONST_SRC_DATA_WORDS: u16 = 2;
    pub const NODE_CONST_SRC_PTR_WORDS: u16 = 0;
    pub const NODE_CONST_SRC_U32_TILE: usize = 0;
    pub const NODE_CONST_SRC_U32_WIRE: usize = 1;
    pub const NODE_CONST_SRC_U16_CONSTANT: usize = 4;

    // PIPTiming: (0, 5)
    pub const PIP_TIMING_DATA_WORDS: u16 = 0;
    pub const PIP_TIMING_PTR_WORDS: u16 = 5;
    pub const PIP_TIMING_PTR_INTERNAL_DELAY: usize = 2;

    // CornerModel: (1, 2)
    pub const CORNER_MODEL_DATA_WORDS: u16 = 1;
    pub const CORNER_MODEL_PTR_WORDS: u16 = 2;
    pub const CORNER_MODEL_U16_SLOW_TAG: usize = 0;
    pub const CORNER_MODEL_U16_FAST_TAG: usize = 1;
    pub const CORNER_MODEL_PTR_SLOW: usize = 0;
    pub const CORNER_MODEL_PTR_FAST: usize = 1;

    // CornerModelValues: (3, 0)
    pub const CORNER_VALUES_DATA_WORDS: u16 = 3;
    pub const CORNER_VALUES_PTR_WORDS: u16 = 0;
    pub const CORNER_VALUES_U16_MIN_TAG: usize = 0;
    pub const CORNER_VALUES_U16_TYP_TAG: usize = 1;
    pub const CORNER_VALUES_F32_MIN: usize = 1;
    pub const CORNER_VALUES_F32_TYP: usize = 2;
    pub const CORNER_VALUES_U16_MAX_TAG: usize = 6;
    pub const CORNER_VALUES_F32_MAX: usize = 4;

    // ConstantType enum
    pub const CONST_NO_PREFERENCE: u16 = 0;
    pub const CONST_GND: u16 = 1;
    pub const CONST_VCC: u16 = 2;

    // Direction enum (shared with LogicalNetlist)
    pub const DIR_INPUT: u16 = 0;
    pub const DIR_OUTPUT: u16 = 1;
    pub const DIR_INOUT: u16 = 2;
}

/// Upstream `LogicalNetlist.capnp` struct layouts and enum values.
pub mod logical_netlist {
    // Netlist: (0, 8)
    pub const NETLIST_DATA_WORDS: u16 = 0;
    pub const NETLIST_PTR_WORDS: u16 = 8;
    pub const NETLIST_PTR_NAME: usize = 0;
    pub const NETLIST_PTR_PROP_MAP: usize = 1;
    pub const NETLIST_PTR_STR_LIST: usize = 2;
    pub const NETLIST_PTR_PORT_LIST: usize = 3;
    pub const NETLIST_PTR_CELL_DECLS: usize = 4;
    pub const NETLIST_PTR_TOP_INST: usize = 5;
    pub const NETLIST_PTR_INST_LIST: usize = 6;
    pub const NETLIST_PTR_CELL_LIST: usize = 7;

    // CellDeclaration: (2, 2)
    pub const CELL_DECL_DATA_WORDS: u16 = 2;
    pub const CELL_DECL_PTR_WORDS: u16 = 2;
    pub const CELL_DECL_U32_NAME: usize = 0;
    pub const CELL_DECL_U32_VIEW: usize = 1;
    pub const CELL_DECL_U32_LIB: usize = 2;
    pub const CELL_DECL_PTR_PROP_MAP: usize = 0;
    pub const CELL_DECL_PTR_PORTS: usize = 1;

    // CellInstance: (2, 1)
    pub const CELL_INST_DATA_WORDS: u16 = 2;
    pub const CELL_INST_PTR_WORDS: u16 = 1;
    pub const CELL_INST_U32_NAME: usize = 0;
    pub const CELL_INST_U32_VIEW: usize = 1;
    pub const CELL_INST_U32_CELL: usize = 2;
    pub const CELL_INST_PTR_PROP_MAP: usize = 0;

    // Cell: (1, 2)
    pub const CELL_DATA_WORDS: u16 = 1;
    pub const CELL_PTR_WORDS: u16 = 2;
    pub const CELL_U32_INDEX: usize = 0;
    pub const CELL_PTR_INSTS: usize = 0;
    pub const CELL_PTR_NETS: usize = 1;

    // Net: (1, 2)
    pub const NET_DATA_WORDS: u16 = 1;
    pub const NET_PTR_WORDS: u16 = 2;
    pub const NET_U32_NAME: usize = 0;
    pub const NET_PTR_PROP_MAP: usize = 0;
    pub const NET_PTR_PORT_INSTS: usize = 1;

    // Port: (1, 2)
    pub const PORT_DATA_WORDS: u16 = 1;
    pub const PORT_PTR_WORDS: u16 = 2;
    pub const PORT_U32_NAME: usize = 0;
    pub const PORT_U16_DIR: usize = 2;
    pub const PORT_U16_BUS_TAG: usize = 3;
    pub const PORT_TAG_BIT: u16 = 0;
    pub const PORT_TAG_BUS: u16 = 1;
    pub const PORT_PTR_PROP_MAP: usize = 0;
    pub const PORT_PTR_BUS: usize = 1;

    // Bus: (1, 0)
    pub const BUS_DATA_WORDS: u16 = 1;
    pub const BUS_PTR_WORDS: u16 = 0;
    pub const BUS_U32_START: usize = 0;
    pub const BUS_U32_END: usize = 1;

    // PortInstance: (2, 0)
    pub const PORT_INST_DATA_WORDS: u16 = 2;
    pub const PORT_INST_PTR_WORDS: u16 = 0;
    pub const PORT_INST_U32_PORT: usize = 0;
    pub const PORT_INST_U16_BUS_IDX_TAG: usize = 2;
    pub const PORT_INST_TAG_SINGLE_BIT: u16 = 0;
    pub const PORT_INST_TAG_IDX: u16 = 1;
    pub const PORT_INST_U16_OWNER_TAG: usize = 3;
    pub const PORT_INST_TAG_EXT_PORT: u16 = 0;
    pub const PORT_INST_TAG_INST: u16 = 1;
    pub const PORT_INST_U32_IDX: usize = 2;
    pub const PORT_INST_U32_INST: usize = 3;

    // PropertyMap: (0, 1)
    pub const PROP_MAP_DATA_WORDS: u16 = 0;
    pub const PROP_MAP_PTR_WORDS: u16 = 1;
    pub const PROP_MAP_PTR_ENTRIES: usize = 0;

    // PropertyMap.Entry: (2, 1)
    pub const PROP_ENTRY_DATA_WORDS: u16 = 2;
    pub const PROP_ENTRY_PTR_WORDS: u16 = 1;
    pub const PROP_ENTRY_U32_KEY: usize = 0;
    pub const PROP_ENTRY_U32_TEXT_OR_INT: usize = 1;
    pub const PROP_ENTRY_BIT_BOOL: usize = 32;
    pub const PROP_ENTRY_U16_TAG: usize = 4;
    pub const PROP_ENTRY_TAG_TEXT: u16 = 0;
    pub const PROP_ENTRY_TAG_INT: u16 = 1;
    pub const PROP_ENTRY_TAG_BOOL: u16 = 2;
    pub const PROP_ENTRY_TAG_BITSTRING: u16 = 3;
    pub const PROP_ENTRY_PTR_BITSTRING: usize = 0;

    // Bitstring: (1, 1)
    pub const BITSTRING_DATA_WORDS: u16 = 1;
    pub const BITSTRING_PTR_WORDS: u16 = 1;
    pub const BITSTRING_U32_WIDTH: usize = 0;
    pub const BITSTRING_PTR_DATA: usize = 0;
}

/// Upstream `PhysicalNetlist.capnp` struct layouts and enum values.
pub mod physical_netlist {
    // PhysNetlist: (0, 8)
    pub const PHYS_NETLIST_DATA_WORDS: u16 = 0;
    pub const PHYS_NETLIST_PTR_WORDS: u16 = 8;
    pub const PHYS_NETLIST_PTR_PART: usize = 0;
    pub const PHYS_NETLIST_PTR_PLACEMENTS: usize = 1;
    pub const PHYS_NETLIST_PTR_PHYS_NETS: usize = 2;
    pub const PHYS_NETLIST_PTR_PHYS_CELLS: usize = 3;
    pub const PHYS_NETLIST_PTR_STR_LIST: usize = 4;
    pub const PHYS_NETLIST_PTR_SITE_INSTS: usize = 5;
    pub const PHYS_NETLIST_PTR_PROPERTIES: usize = 6;
    pub const PHYS_NETLIST_PTR_NULL_NET: usize = 7;

    // CellPlacement: (3, 2)
    pub const CELL_PLACEMENT_DATA_WORDS: u16 = 3;
    pub const CELL_PLACEMENT_PTR_WORDS: u16 = 2;
    pub const CELL_PLACEMENT_U32_CELL_NAME: usize = 0;
    pub const CELL_PLACEMENT_U32_TYPE: usize = 1;
    pub const CELL_PLACEMENT_U32_SITE: usize = 2;
    pub const CELL_PLACEMENT_U32_BEL: usize = 3;
    pub const CELL_PLACEMENT_BIT_IS_BEL_FIXED: usize = 128;
    pub const CELL_PLACEMENT_BIT_IS_SITE_FIXED: usize = 129;
    pub const CELL_PLACEMENT_U32_ALT_SITE_TYPE: usize = 5;
    pub const CELL_PLACEMENT_PTR_PIN_MAP: usize = 0;
    pub const CELL_PLACEMENT_PTR_OTHER_BELS: usize = 1;

    // PinMapping: (2, 1)
    pub const PIN_MAPPING_DATA_WORDS: u16 = 2;
    pub const PIN_MAPPING_PTR_WORDS: u16 = 1;
    pub const PIN_MAPPING_U32_CELL_PIN: usize = 0;
    pub const PIN_MAPPING_U32_BEL: usize = 1;
    pub const PIN_MAPPING_U32_BEL_PIN: usize = 2;
    pub const PIN_MAPPING_BIT_IS_FIXED: usize = 96;
    pub const PIN_MAPPING_U16_OTHER_CELL_TAG: usize = 7;
    pub const PIN_MAPPING_TAG_MULTI: u16 = 0;
    pub const PIN_MAPPING_TAG_OTHER_CELL: u16 = 1;
    pub const PIN_MAPPING_PTR_OTHER_CELL: usize = 0;

    // MultiCellPinMapping: (1, 0)
    pub const MULTI_CELL_PIN_DATA_WORDS: u16 = 1;
    pub const MULTI_CELL_PIN_PTR_WORDS: u16 = 0;
    pub const MULTI_CELL_PIN_U32_MULTI_CELL: usize = 0;
    pub const MULTI_CELL_PIN_U32_MULTI_TYPE: usize = 1;

    // PhysCell: (1, 0)
    pub const PHYS_CELL_DATA_WORDS: u16 = 1;
    pub const PHYS_CELL_PTR_WORDS: u16 = 0;
    pub const PHYS_CELL_U32_CELL_NAME: usize = 0;
    pub const PHYS_CELL_U16_PHYS_TYPE: usize = 2;
    pub const PHYS_CELL_TYPE_LOCKED: u16 = 0;
    pub const PHYS_CELL_TYPE_PORT: u16 = 1;
    pub const PHYS_CELL_TYPE_GND: u16 = 2;
    pub const PHYS_CELL_TYPE_VCC: u16 = 3;

    // PhysNet: (1, 3)
    pub const PHYS_NET_DATA_WORDS: u16 = 1;
    pub const PHYS_NET_PTR_WORDS: u16 = 3;
    pub const PHYS_NET_U32_NAME: usize = 0;
    pub const PHYS_NET_U16_TYPE: usize = 2;
    pub const PHYS_NET_PTR_SOURCES: usize = 0;
    pub const PHYS_NET_PTR_STUBS: usize = 1;
    pub const PHYS_NET_PTR_STUB_NODES: usize = 2;
    pub const NET_TYPE_SIGNAL: u16 = 0;
    pub const NET_TYPE_GND: u16 = 1;
    pub const NET_TYPE_VCC: u16 = 2;

    // RouteBranch: (1, 2)
    pub const ROUTE_BRANCH_DATA_WORDS: u16 = 1;
    pub const ROUTE_BRANCH_PTR_WORDS: u16 = 2;
    pub const ROUTE_BRANCH_U16_SEG_TAG: usize = 0;
    pub const ROUTE_SEG_TAG_BEL_PIN: u16 = 0;
    pub const ROUTE_SEG_TAG_SITE_PIN: u16 = 1;
    pub const ROUTE_SEG_TAG_PIP: u16 = 2;
    pub const ROUTE_SEG_TAG_SITE_PIP: u16 = 3;
    pub const ROUTE_BRANCH_PTR_SEGMENT: usize = 0;
    pub const ROUTE_BRANCH_PTR_BRANCHES: usize = 1;

    // PhysBelPin: (2, 0)
    pub const PHYS_BEL_PIN_DATA_WORDS: u16 = 2;
    pub const PHYS_BEL_PIN_PTR_WORDS: u16 = 0;
    pub const PHYS_BEL_PIN_U32_SITE: usize = 0;
    pub const PHYS_BEL_PIN_U32_BEL: usize = 1;
    pub const PHYS_BEL_PIN_U32_PIN: usize = 2;

    // PhysSitePin: (1, 0)
    pub const PHYS_SITE_PIN_DATA_WORDS: u16 = 1;
    pub const PHYS_SITE_PIN_PTR_WORDS: u16 = 0;
    pub const PHYS_SITE_PIN_U32_SITE: usize = 0;
    pub const PHYS_SITE_PIN_U32_PIN: usize = 1;

    // PhysPIP: (3, 0)
    pub const PHYS_PIP_DATA_WORDS: u16 = 3;
    pub const PHYS_PIP_PTR_WORDS: u16 = 0;
    pub const PHYS_PIP_U32_TILE: usize = 0;
    pub const PHYS_PIP_U32_WIRE0: usize = 1;
    pub const PHYS_PIP_U32_WIRE1: usize = 2;
    pub const PHYS_PIP_BIT_FORWARD: usize = 96;
    pub const PHYS_PIP_BIT_IS_FIXED: usize = 97;
    pub const PHYS_PIP_U16_SITE_TAG: usize = 7;
    pub const PHYS_PIP_TAG_NO_SITE: u16 = 0;
    pub const PHYS_PIP_TAG_SITE: u16 = 1;
    pub const PHYS_PIP_U32_SITE: usize = 4;

    // PhysSitePIP: (2, 0)
    pub const PHYS_SITE_PIP_DATA_WORDS: u16 = 2;
    pub const PHYS_SITE_PIP_PTR_WORDS: u16 = 0;
    pub const PHYS_SITE_PIP_U32_SITE: usize = 0;
    pub const PHYS_SITE_PIP_U32_BEL: usize = 1;
    pub const PHYS_SITE_PIP_U32_PIN: usize = 2;
    pub const PHYS_SITE_PIP_BIT_IS_FIXED: usize = 96;
    pub const PHYS_SITE_PIP_U16_INVERT_TAG: usize = 7;
    pub const PHYS_SITE_PIP_TAG_IS_INVERTING: u16 = 0;
    pub const PHYS_SITE_PIP_TAG_INVERTS: u16 = 1;
    pub const PHYS_SITE_PIP_BIT_IS_INVERTING: usize = 97;

    // PhysNode: (2, 0)
    pub const PHYS_NODE_DATA_WORDS: u16 = 2;
    pub const PHYS_NODE_PTR_WORDS: u16 = 0;
    pub const PHYS_NODE_U32_TILE: usize = 0;
    pub const PHYS_NODE_U32_WIRE: usize = 1;
    pub const PHYS_NODE_BIT_IS_FIXED: usize = 64;

    // SiteInstance: (1, 0)
    pub const SITE_INSTANCE_DATA_WORDS: u16 = 1;
    pub const SITE_INSTANCE_PTR_WORDS: u16 = 0;
    pub const SITE_INSTANCE_U32_SITE: usize = 0;
    pub const SITE_INSTANCE_U32_TYPE: usize = 1;

    // Property: (1, 0)
    pub const PROPERTY_DATA_WORDS: u16 = 1;
    pub const PROPERTY_PTR_WORDS: u16 = 0;
    pub const PROPERTY_U32_KEY: usize = 0;
    pub const PROPERTY_U32_VALUE: usize = 1;
}
