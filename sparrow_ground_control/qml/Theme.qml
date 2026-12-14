pragma Singleton
import QtQuick

// Design tokens. One place for colour, spacing, type and radii so every component stays consistent.
QtObject {
    // surfaces (darkest -> lightest)
    readonly property color bg0: "#0b0f14"       // app / map backdrop
    readonly property color bg1: "#12181f"       // panels
    readonly property color bg2: "#19212a"       // cards
    readonly property color bg3: "#212b36"       // raised / hover
    readonly property color line: "#263240"      // hairlines
    readonly property color lineSoft: "#1c2530"
    // text
    readonly property color text: "#e8eef4"
    readonly property color textDim: "#9ba9b7"
    readonly property color textFaint: "#697786"
    // brand + semantic (status colours are reserved for state; never used as series colours)
    readonly property color accent: "#4c9aff"
    readonly property color accentDim: "#1d3a5f"
    readonly property color ok: "#3fb27f"
    readonly property color warn: "#e0a23c"
    readonly property color bad: "#e5534b"
    readonly property color badDim: "#4a1f1d"
    // 4-pt spacing scale
    readonly property int s1: 4
    readonly property int s2: 8
    readonly property int s3: 12
    readonly property int s4: 16
    readonly property int s5: 24
    // radii
    readonly property int rSm: 6
    readonly property int rMd: 10
    readonly property int rLg: 14
    // type scale (px)
    readonly property int fCaption: 11
    readonly property int fBody: 12
    readonly property int fBodyL: 13
    readonly property int fTitle: 15
    readonly property int fNumber: 20
    function legColor(i) { return ["#4c9aff", "#a78bfa", "#f472b6", "#22d3ee", "#fbbf24", "#a3e635"][i % 6] }
}
