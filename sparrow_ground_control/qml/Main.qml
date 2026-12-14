import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs
import SparrowGC

ApplicationWindow {
    id: win
    width: 1440; height: 860; minimumWidth: 1000; minimumHeight: 600
    visible: true
    title: "SPARROW Ground Control"
    color: "#10151b"

    readonly property color panel: "#171e26"
    readonly property color line: "#26303b"
    readonly property color ink: "#e6edf3"
    readonly property color mute: "#8b98a5"
    readonly property color acc: "#4aa3ff"
    readonly property color okc: "#46c37b"
    readonly property color warnc: "#f0b34a"
    readonly property color badc: "#ef5350"

    function kindColor(k) { return k === "ok" ? okc : k === "bad" ? badc : k === "warn" ? warnc : mute }

    component Chip: Rectangle {
        property alias text: lbl.text
        property color tone: win.mute
        height: 22; radius: 11; color: "transparent"; border.color: tone; implicitWidth: lbl.implicitWidth + 18
        Text { id: lbl; anchors.centerIn: parent; color: parent.tone; font.pixelSize: 12 }
    }
    component Head: Text { color: win.mute; font.pixelSize: 11; font.letterSpacing: 1.2; font.capitalization: Font.AllUppercase }
    component Btn: Button {
        id: b
        property bool on: false
        font.pixelSize: 12
        contentItem: Text { text: b.text; color: b.on ? "#04121f" : win.ink; horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter; font: b.font; opacity: b.enabled ? 1 : 0.45 }
        background: Rectangle { radius: 5; color: b.on ? win.acc : "#222c37"; border.color: b.hovered && b.enabled ? win.acc : win.line }
    }
    component Stat: Rectangle {
        property string label; property string value; property color tone: win.ink
        Layout.fillWidth: true; implicitHeight: 46; radius: 6; color: "#0e1319"; border.color: win.line
        Column { anchors.fill: parent; anchors.margins: 6; spacing: 0
            Text { text: label; color: win.mute; font.pixelSize: 11 }
            Text { text: value; color: tone; font.pixelSize: 16; font.bold: true } }
    }

    header: Rectangle {
        height: 46; color: win.panel
        Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: win.line }
        RowLayout {
            anchors.fill: parent; anchors.leftMargin: 12; anchors.rightMargin: 12; spacing: 10
            Text { text: "SPARROW"; color: win.ink; font.pixelSize: 15; font.bold: true; font.letterSpacing: 1.5 }
            Text { text: "Ground Control"; color: win.mute; font.pixelSize: 15 }
            Chip { text: app.linkText; tone: app.linkConnected ? win.okc : win.warnc }
            Chip { text: app.planState; tone: win.kindColor(app.planStateKind) }
            Item { Layout.fillWidth: true }
            Button {
                id: stopBtn; text: "STOP REQUEST"; Layout.preferredHeight: 32; Layout.preferredWidth: 150
                ToolTip.visible: hovered; ToolTip.text: "Sends a stop REQUEST. The hardware E-stop / Teensy watchdog is the real stop."
                contentItem: Text { text: stopBtn.text; color: "white"; font.bold: true; font.pixelSize: 13; font.letterSpacing: 1; horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter }
                background: Rectangle { radius: 5; color: stopBtn.hovered ? "#d3382f" : "#b3261e"; border.color: "#ff6f66" }
                onClicked: app.requestStop()
            }
        }
    }

    RowLayout {
        anchors.fill: parent; spacing: 0

        // ---------------- left: controls
        Rectangle {
            Layout.preferredWidth: 280; Layout.fillHeight: true; color: win.panel
            Rectangle { anchors.right: parent.right; width: 1; height: parent.height; color: win.line }
            ScrollView {
                anchors.fill: parent; anchors.margins: 10; clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: parent.width; spacing: 10
                    Head { text: "Route" }
                    RowLayout { spacing: 0
                        Btn { text: "Fastest"; on: app.mode === "fastest"; Layout.fillWidth: true; onClicked: app.mode = "fastest" }
                        Btn { text: "Safest"; on: app.mode === "safest"; Layout.fillWidth: true; onClicked: app.mode = "safest" } }
                    CheckBox { text: "Sunlight only (avoid shadow)"; checked: app.sunlight; onToggled: app.sunlight = checked
                        contentItem: Text { text: parent.text; color: win.ink; leftPadding: parent.indicator.width + 6; verticalAlignment: Text.AlignVCenter; font.pixelSize: 12 } }
                    GridLayout { columns: 2; columnSpacing: 8; rowSpacing: 6; Layout.fillWidth: true
                        Text { text: "Sun clock offset (slots)"; color: win.ink; font.pixelSize: 12; Layout.fillWidth: true }
                        SpinBox { from: 0; to: 359; value: app.sunOffset; editable: true; onValueModified: app.sunOffset = value; Layout.preferredWidth: 110 }
                        Text { text: "Start battery (Wh)"; color: win.ink; font.pixelSize: 12; Layout.fillWidth: true }
                        SpinBox { from: 0; to: 330; value: app.batteryWh; editable: true; onValueModified: app.batteryWh = value; Layout.preferredWidth: 110 }
                        Text { text: "Max climb slope (deg)"; color: win.ink; font.pixelSize: 12; Layout.fillWidth: true }
                        SpinBox { from: 1; to: 45; value: app.climbDeg; editable: true; onValueModified: app.climbDeg = value; Layout.preferredWidth: 110 } }
                    Text { text: "25 vs 30 deg is an unresolved project requirement, so this is a parameter. Safest starts at its own tighter limit."
                        color: win.mute; font.pixelSize: 11; wrapMode: Text.WordWrap; Layout.fillWidth: true }
                    RowLayout { spacing: 6
                        Btn { text: "Plan now"; onClicked: app.planNow() }
                        Btn { text: "Clear waypoints"; onClicked: app.clearWaypoints() } }
                    CheckBox { text: "Re-plan automatically on change"; checked: app.autoPlan; onToggled: app.autoPlan = checked
                        contentItem: Text { text: parent.text; color: win.ink; leftPadding: parent.indicator.width + 6; verticalAlignment: Text.AlignVCenter; font.pixelSize: 12 } }

                    Rectangle { Layout.fillWidth: true; height: 1; color: win.line }
                    Head { text: "Map tool" }
                    RowLayout { spacing: 0
                        Repeater { model: [["wp", "Waypoints"], ["rover", "Rover"], ["keep", "Keep-out"], ["pan", "Pan"]]
                            Btn { text: modelData[1]; on: app.tool === modelData[0]; Layout.fillWidth: true; onClicked: app.tool = modelData[0] } } }
                    CheckBox { text: "Shade terrain steeper than the limit"; checked: app.showSteep; onToggled: app.showSteep = checked
                        contentItem: Text { text: parent.text; color: win.ink; leftPadding: parent.indicator.width + 6; verticalAlignment: Text.AlignVCenter; font.pixelSize: 12 } }
                    RowLayout { spacing: 6
                        Btn { text: "Clear keep-outs"; onClicked: app.clearKeepouts() }
                        Btn { text: "Fit map"; onClicked: map.fit() } }
                    Text { text: "Left-click adds a waypoint; drag to move; right-click a waypoint removes it. Right/middle-drag pans, wheel zooms."
                        color: win.mute; font.pixelSize: 11; wrapMode: Text.WordWrap; Layout.fillWidth: true }
                    Repeater { model: app.waypoints
                        RowLayout { Layout.fillWidth: true
                            Text { text: (index + 1) + ".  " + modelData.text; color: modelData.failed ? win.badc : win.ink; font.pixelSize: 12; Layout.fillWidth: true }
                            Btn { text: "x"; implicitWidth: 26; onClicked: app.removeWaypoint(index) } } }

                    Rectangle { Layout.fillWidth: true; height: 1; color: win.line }
                    Head { text: "Rover" }
                    RowLayout { Text { text: "Position"; color: win.mute; font.pixelSize: 12; Layout.fillWidth: true } Text { text: app.roverText; color: win.ink; font.pixelSize: 12 } }
                    RowLayout { Text { text: "Telemetry"; color: win.mute; font.pixelSize: 12; Layout.fillWidth: true } Text { text: "no link"; color: win.ink; font.pixelSize: 12 } }
                    Btn { text: "Drive route (needs rover link)"; enabled: false; Layout.fillWidth: true
                        ToolTip.visible: hovered; ToolTip.text: "Not available in standalone mode." }
                    Text { text: "The app only requests motion. Stop and safing live on the rover's Teensy; STOP REQUEST does not replace the hardware E-stop."
                        color: win.mute; font.pixelSize: 11; wrapMode: Text.WordWrap; Layout.fillWidth: true }

                    Rectangle { Layout.fillWidth: true; height: 1; color: win.line }
                    Head { text: "Plan file" }
                    RowLayout { spacing: 6
                        Btn { text: "Export plan JSON"; enabled: app.hasRoute; onClicked: exportDlg.open() }
                        Btn { text: "Import plan JSON"; onClicked: importDlg.open() } }
                    Head { text: "Map" }
                    Text { text: app.terrainInfo; color: win.mute; font.pixelSize: 11; wrapMode: Text.WordWrap; Layout.fillWidth: true }
                    ProgressBar { visible: !app.terrainReady; value: app.overviewProgress; Layout.fillWidth: true }
                }
            }
        }

        // ---------------- centre: map
        Item {
            Layout.fillWidth: true; Layout.fillHeight: true
            MapView { id: map; anchors.fill: parent; backend: app
                onHoverInfo: (t) => readout.text = t }
            Rectangle { anchors.left: parent.left; anchors.bottom: parent.bottom; anchors.margins: 8; radius: 4; color: "#aa000000"
                width: readout.implicitWidth + 16; height: 24
                Text { id: readout; anchors.centerIn: parent; text: "move over the map"; color: win.ink; font.family: "Menlo"; font.pixelSize: 12 } }
            Rectangle { anchors.right: parent.right; anchors.top: parent.top; anchors.margins: 8; radius: 4; color: "#aa000000"; width: lg.implicitWidth + 16; height: 24
                Text { id: lg; anchors.centerIn: parent; color: win.mute; font.pixelSize: 11; text: "route   red = steeper than limit   amber = keep-out" } }
            Column { anchors.right: parent.right; anchors.bottom: parent.bottom; anchors.margins: 8; spacing: 4
                Btn { text: "+"; implicitWidth: 30; onClicked: map.zoomBy(1.5) }
                Btn { text: "-"; implicitWidth: 30; onClicked: map.zoomBy(1 / 1.5) } }
        }

        // ---------------- right: results
        Rectangle {
            Layout.preferredWidth: 380; Layout.fillHeight: true; color: win.panel
            Rectangle { anchors.left: parent.left; width: 1; height: parent.height; color: win.line }
            ScrollView {
                anchors.fill: parent; anchors.margins: 10; clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: parent.width; spacing: 10
                    Head { text: "Route summary" }
                    Text { text: "battery = model estimate (placeholder, not a measurement)"; color: win.warnc; font.pixelSize: 11 }
                    Text { visible: !app.hasRoute; color: win.mute; font.pixelSize: 12; wrapMode: Text.WordWrap; Layout.fillWidth: true
                        text: app.waypoints.length ? "Waiting for a plan..." : "Pick the rover position (Rover tool), then click waypoints on the map." }
                    GridLayout { visible: app.hasRoute; columns: 2; columnSpacing: 6; rowSpacing: 6; Layout.fillWidth: true
                        Stat { label: "Distance"; value: app.summary.distance ?? "" }
                        Stat { label: "Travel time"; value: app.summary.time ?? "" }
                        Stat { label: "Battery at end (est.)"; value: app.summary.endWh ?? ""; tone: app.summary.low ? win.badc : win.ink }
                        Stat { label: "Lowest battery (est.)"; value: app.summary.minWh ?? ""; tone: app.summary.low ? win.badc : (app.summary.nearFloor ? win.warnc : win.ink) }
                        Stat { label: "Mode"; value: app.summary.mode ?? "" }
                        Stat { label: "Planning time"; value: app.summary.planMs ?? "" } }
                    Rectangle { visible: app.alerts !== ""; Layout.fillWidth: true; implicitHeight: al.implicitHeight + 12; radius: 6; color: "#18ef5350"; border.color: win.badc
                        Text { id: al; x: 8; y: 6; width: parent.width - 16; text: app.alerts; color: win.badc; wrapMode: Text.WordWrap; font.pixelSize: 12 } }

                    Head { text: "Legs" }
                    Repeater { model: app.legs
                        Rectangle { Layout.fillWidth: true; implicitHeight: lc.implicitHeight + 10; radius: 5; color: "#0e1319"; border.color: modelData.ok ? win.line : win.badc
                            ColumnLayout { id: lc; x: 8; y: 5; width: parent.width - 16; spacing: 1
                                Text { text: "Leg " + modelData.index + (modelData.ok ? "" : "  -  " + modelData.reject); color: modelData.ok ? win.ink : win.badc; font.bold: true; font.pixelSize: 12 }
                                Text { visible: modelData.ok; color: win.mute; font.pixelSize: 11; Layout.fillWidth: true; wrapMode: Text.WordWrap
                                    text: modelData.dist + "  |  " + modelData.time + "  |  max slope " + modelData.slope + "  |  battery " + modelData.battery + " Wh  |  planned in " + modelData.plan }
                                Text { visible: !modelData.ok; text: modelData.message; color: win.badc; font.pixelSize: 11; Layout.fillWidth: true; wrapMode: Text.WordWrap } } } }

                    Head { text: "Elevation" }
                    ChartItem { backend: app; kind: "elevation"; Layout.fillWidth: true; Layout.preferredHeight: 150 }
                    Head { text: "Projected battery" }
                    ChartItem { backend: app; kind: "battery"; Layout.fillWidth: true; Layout.preferredHeight: 170 }
                }
            }
        }
    }

    Rectangle {
        id: toastBox; visible: false; anchors.horizontalCenter: parent.horizontalCenter; anchors.bottom: parent.bottom; anchors.bottomMargin: 22
        radius: 6; color: "#222c37"; border.color: bad ? win.badc : win.line; property bool bad: false
        width: Math.min(parent.width * 0.7, tt.implicitWidth + 28); height: tt.implicitHeight + 16
        Text { id: tt; anchors.centerIn: parent; width: parent.width - 28; wrapMode: Text.WordWrap; color: win.ink; font.pixelSize: 12 }
        Timer { id: toastTimer; interval: 5000; onTriggered: toastBox.visible = false }
    }
    Connections { target: app
        function onToast(msg, bad) { tt.text = msg; toastBox.bad = bad; toastBox.visible = true; toastTimer.interval = bad ? 8000 : 3500; toastTimer.restart() } }

    FileDialog { id: exportDlg; title: "Export plan"; fileMode: FileDialog.SaveFile; nameFilters: ["Route JSON (*.json)"]; defaultSuffix: "json"
        onAccepted: app.exportPlan(selectedFile.toString().replace("file://", "")) }
    FileDialog { id: importDlg; title: "Import plan"; fileMode: FileDialog.OpenFile; nameFilters: ["Route JSON (*.json)"]
        onAccepted: app.importPlan(selectedFile.toString().replace("file://", "")) }
}
