import QtQuick
import QtQuick.Shapes

// Vector icons on a 24x24 grid (stroke style). Drawn with Shapes so they follow `color` and render on any backend.
Item {
    id: root
    property string name: ""
    property color color: Theme.text
    property real size: 18
    property real stroke: 2
    implicitWidth: size; implicitHeight: size
    readonly property var paths: ({
        "pin": ["M12 21s-6-5.2-6-10a6 6 0 0 1 12 0c0 4.8-6 10-6 10z", "M12 8.6a2.4 2.4 0 1 0 .01 0z"],
        "rover": ["M12 3l7 17-7-4-7 4z"],
        "keepout": ["M4.5 4.5h15v15h-15z", "M4.5 19.5l15-15"],
        "pan": ["M12 3v18M3 12h18M12 3l-3 3M12 3l3 3M12 21l-3-3M12 21l3-3M3 12l3-3M3 12l3 3M21 12l-3-3M21 12l-3 3"],
        "close": ["M6 6l12 12M18 6L6 18"],
        "plus": ["M12 5v14M5 12h14"],
        "minus": ["M5 12h14"],
        "fit": ["M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"],
        "play": ["M8 5l11 7-11 7z"],
        "pause": ["M8 5v14M16 5v14"],
        "skip": ["M5 5l10 7-10 7zM19 5v14"],
        "restart": ["M4 12a8 8 0 1 0 2.6-5.9M4 4v5h5"],
        "export": ["M12 15V3M7 8l5-5 5 5M4 21h16"],
        "import": ["M12 3v12M7 10l5 5 5-5M4 21h16"],
        "trash": ["M5 7h14M10 7V4h4v3M7 7l1 13h8l1-13"],
        "alert": ["M12 3l10 18H2z", "M12 10v5M12 18v.01"],
        "check": ["M5 12.5l4.5 4.5L19 7.5"],
        "link": ["M9 12a4 4 0 0 1 4-4h3M15 12a4 4 0 0 1-4 4H8M8 12h8"],
        "stop": ["M8 3h8l5 5v8l-5 5H8l-5-5V8z", "M9 9l6 6M15 9l-6 6"],
        "eye": ["M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12z", "M12 9.5a2.5 2.5 0 1 0 .01 0z"],
        "layers": ["M12 3l9 5-9 5-9-5z", "M3 13l9 5 9-5"],
        "battery": ["M3 8h15v8H3z", "M18 11h3v2h-3z"],
        "ruler": ["M3 16L16 3l5 5L8 21z", "M9 8l2 2M12 5l2 2M6 11l2 2"]
    })
    Item {
        width: 24; height: 24; scale: root.size / 24; transformOrigin: Item.TopLeft
        Repeater {
            model: root.paths[root.name] || []
            Shape {
                width: 24; height: 24; preferredRendererType: Shape.CurveRenderer
                ShapePath {
                    strokeColor: root.color; strokeWidth: root.stroke
                    fillColor: (root.name === "play" || root.name === "skip") ? root.color : "transparent"
                    capStyle: ShapePath.RoundCap; joinStyle: ShapePath.RoundJoin
                    PathSvg { path: modelData }
                }
            }
        }
    }
}
