import QtQuick
import QtQuick.Controls
import QtQuick.Layouts
import QtQuick.Dialogs
import SparrowGC

ApplicationWindow {
    id: win
    width: 1520; height: 900; minimumWidth: 1100; minimumHeight: 640
    visible: true
    title: "SPARROW Ground Control"
    color: Theme.bg0

    function kindColor(k) { return k === "ok" ? Theme.ok : k === "bad" ? Theme.bad : k === "warn" ? Theme.warn : Theme.textDim }

    // ============================================================ top bar
    header: Rectangle {
        height: 52; color: Theme.bg1
        Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: Theme.line }
        RowLayout {
            anchors.fill: parent; anchors.leftMargin: Theme.s4; anchors.rightMargin: Theme.s4; spacing: Theme.s3
            Rectangle { width: 28; height: 28; radius: 8; color: Theme.accent
                Text { anchors.centerIn: parent; text: "S"; color: "#06121f"; font.pixelSize: 16; font.weight: Font.Black } }
            Column { spacing: 0
                Text { text: "SPARROW"; color: Theme.text; font.pixelSize: Theme.fTitle; font.weight: Font.Bold; font.letterSpacing: 1.6 }
                Text { text: "Ground Control"; color: Theme.textFaint; font.pixelSize: Theme.fCaption } }
            Item { width: Theme.s3 }
            Badge { text: app.linkText; tone: app.linkConnected ? Theme.ok : Theme.warn }
            Badge { text: app.planState; tone: win.kindColor(app.planStateKind) }
            Item { Layout.fillWidth: true }
            Btn { id: stopBtn; kind: "danger"; icon: "stop"; text: "STOP REQUEST"; Layout.preferredWidth: 160
                onClicked: app.requestStop()
                ToolTip.visible: false }
        }
    }

    RowLayout {
        anchors.fill: parent; spacing: 0

        // ============================================================ tool rail
        Rectangle {
            Layout.preferredWidth: 56; Layout.fillHeight: true; color: Theme.bg1
            Rectangle { anchors.right: parent.right; width: 1; height: parent.height; color: Theme.line }
            Column {
                anchors.horizontalCenter: parent.horizontalCenter; anchors.top: parent.top; anchors.topMargin: Theme.s3; spacing: Theme.s2
                IconBtn { icon: "pin"; tip: "Waypoints: click the map to add (drag empty map to pan), drag a point to move it, right-click to remove it"; active: app.tool === "wp"; onClicked: app.tool = "wp" }
                IconBtn { icon: "rover"; tip: "Rover position"; active: app.tool === "rover"; onClicked: app.tool = "rover" }
                IconBtn { icon: "keepout"; tip: "Keep-out zone: drag a rectangle"; active: app.tool === "keep"; onClicked: app.tool = "keep" }
                IconBtn { icon: "pan"; tip: "Pan: drag the map. Nothing is placed in this mode. (Scroll wheel zooms; two-finger trackpad scroll pans)"; active: app.tool === "pan"; onClicked: app.tool = "pan" }
                Rectangle { width: 24; height: 1; color: Theme.line; anchors.horizontalCenter: parent.horizontalCenter }
                IconBtn { icon: "trash"; tip: "Clear keep-out zones"; onClicked: app.clearKeepouts() }
            }
        }

        // ============================================================ left: mission panel
        Rectangle {
            Layout.preferredWidth: 296; Layout.fillHeight: true; color: Theme.bg1
            Rectangle { anchors.right: parent.right; width: 1; height: parent.height; color: Theme.line }
            ColumnLayout {
                anchors.fill: parent; spacing: 0
                ScrollView {
                    Layout.fillWidth: true; Layout.fillHeight: true; clip: true; contentWidth: availableWidth
                    ColumnLayout {
                        width: parent.width - Theme.s4 * 2; x: Theme.s4; spacing: Theme.s3
                        Item { height: 1 }
                        Card { title: "Route type"; subtitle: "How the planner trades speed against safety"
                            Seg { model: [{ value: "fastest", label: "Fastest" }, { value: "safest", label: "Safest" }]; current: app.mode; onPicked: (v) => app.mode = v }
                        }
                        Card { title: "Visiting order"; subtitle: "Waypoints with 2 or more points"
                            Seg { model: [{ value: "given", label: "As placed" }, { value: "fastest", label: "Fastest order" }]; current: app.orderMode; onPicked: (v) => app.orderMode = v }
                        }
                        Card { title: "Constraints"
                            Toggle { label: "Sunlight only"; hint: "Treat shadow as a hard obstacle"; checked: app.sunlight; onToggled: (v) => app.sunlight = v }
                            NumberField { label: "Sun clock offset"; unit: "slots"; from: 0; to: 359; value: app.sunOffset; onEdited: (v) => app.sunOffset = Math.round(v) }
                            NumberField { label: "Start battery"; unit: "Wh"; from: 0; to: 330; step: 5; value: app.batteryWh; onEdited: (v) => app.batteryWh = v }
                            NumberField { label: "Search node limit"; unit: "M"; zeroText: "Auto"; from: 0; to: 2000; step: 10; value: app.nodeLimitM; onEdited: (v) => app.nodeLimitM = v }
                            NumberField { label: "Max climb slope"; unit: "deg"; from: 1; to: 45; value: app.climbDeg; onEdited: (v) => app.climbDeg = v }
                            Text { text: "25 vs 30 deg is an open project requirement, so it is a parameter. Battery numbers are a placeholder model."
                                color: Theme.textFaint; font.pixelSize: Theme.fCaption; wrapMode: Text.WordWrap; Layout.fillWidth: true }
                        }
                        Card { title: "Waypoints"; subtitle: app.waypoints.length ? app.waypoints.length + " (numbered as you placed them)" : "None yet"
                            trailing: [ IconBtn { icon: "trash"; size: 28; tip: "Remove all waypoints"; enabled: app.waypoints.length > 0; onClicked: app.clearWaypoints() } ]
                            Rectangle { Layout.fillWidth: true; implicitHeight: 40; radius: Theme.rSm; color: Theme.bg0; border.color: Theme.lineSoft
                                RowLayout { anchors.fill: parent; anchors.margins: Theme.s2; spacing: Theme.s2
                                    Icon { name: "rover"; size: 16; color: Theme.ok }
                                    Column { Layout.fillWidth: true
                                        Text { text: "Rover start"; color: Theme.textFaint; font.pixelSize: 10 }
                                        Text { text: app.roverText; color: Theme.text; font.pixelSize: Theme.fBody } } } }
                            Repeater { model: app.waypoints
                                Rectangle { Layout.fillWidth: true; implicitHeight: 46; radius: Theme.rSm; color: Theme.bg0; border.color: modelData.failed ? Theme.bad : Theme.lineSoft
                                    RowLayout { anchors.fill: parent; anchors.margins: Theme.s2; spacing: Theme.s3
                                        Rectangle { width: 24; height: 24; radius: 12; color: Theme.legColor(modelData.legIndex)
                                            Text { anchors.centerIn: parent; text: index + 1; color: "#06121f"; font.pixelSize: 12; font.weight: Font.Bold } }
                                        Column { Layout.fillWidth: true; Layout.minimumWidth: 0
                                            Text { text: modelData.text; color: Theme.text; font.pixelSize: Theme.fBody }
                                            Text { property var leg: app.legs[modelData.legIndex]
                                                text: leg === undefined ? "" : (leg.ok ? leg.dist + "  ·  " + leg.time : "not reachable: " + leg.reject)
                                                color: leg !== undefined && !leg.ok ? Theme.bad : Theme.textFaint; font.pixelSize: 11; elide: Text.ElideRight; width: parent.width } }
                                        IconBtn { icon: "trash"; size: 26; tip: "Remove"; onClicked: app.removeWaypoint(index) } } } }
                            Text { visible: app.waypoints.length === 0; Layout.fillWidth: true; wrapMode: Text.WordWrap; color: Theme.textFaint; font.pixelSize: Theme.fBody
                                text: "Pick the waypoint tool on the left rail, then click the map." }
                        }
                        Card { title: "Display"
                            Text { text: "Map layer"; color: Theme.textDim; font.pixelSize: Theme.fCaption }
                            Seg { model: [{ value: "0", label: "Relief" }, { value: "1", label: "Elevation" }, { value: "2", label: "Slope" }]; current: String(app.mapStyle); onPicked: (v) => app.mapStyle = Number(v) }
                            Toggle { label: "Contour lines"; hint: "Height lines: tell hills from hollows"; checked: app.contours; onToggled: (v) => app.contours = v }
                            Toggle { label: "Shade steep terrain"; hint: "Red where slope exceeds the climb limit"; checked: app.showSteep; onToggled: (v) => app.showSteep = v }
                            Toggle { label: "Re-plan after every edit"; checked: app.autoPlan; onToggled: (v) => app.autoPlan = v }
                        }
                        Card { title: "Rover link"; subtitle: "Not connected"
                            Text { Layout.fillWidth: true; wrapMode: Text.WordWrap; color: Theme.textFaint; font.pixelSize: Theme.fCaption
                                text: "This app only requests plans and motion. Stop and safing live on the rover's Teensy; STOP REQUEST never replaces the hardware E-stop." }
                            Btn { text: "Drive route"; icon: "play"; enabled: false; Layout.fillWidth: true }
                        }
                        Item { height: Theme.s2 }
                    }
                }
                Rectangle { Layout.fillWidth: true; height: 1; color: Theme.line }
                ColumnLayout { Layout.fillWidth: true; Layout.margins: Theme.s4; spacing: Theme.s2
                    Btn { kind: "primary"; icon: "play"; text: "Plan route"; Layout.fillWidth: true; onClicked: app.planNow() }
                    RowLayout { spacing: Theme.s2
                        Btn { icon: "trash"; text: "Clear"; enabled: app.waypoints.length > 0; Layout.fillWidth: true; onClicked: app.clearWaypoints() }
                        Btn { icon: "export"; text: "Export"; enabled: app.hasRoute; Layout.fillWidth: true; onClicked: exportDlg.open() }
                        Btn { icon: "import"; text: "Import"; Layout.fillWidth: true; onClicked: importDlg.open() } }
                }
            }
        }

        // ============================================================ centre: map
        Item {
            Layout.fillWidth: true; Layout.fillHeight: true
            MapView { id: map; anchors.fill: parent; backend: app; onHoverInfo: (t) => readout.text = t }

            // map facts (top-left)
            Rectangle { x: Theme.s3; y: Theme.s3; radius: Theme.rSm; color: Qt.alpha(Theme.bg1, 0.88); border.color: Theme.line
                width: infoCol.implicitWidth + Theme.s4 * 2; height: infoCol.implicitHeight + Theme.s3 * 2
                Column { id: infoCol; anchors.centerIn: parent; spacing: 4
                    Text { text: app.terrainInfo; color: Theme.textDim; font.pixelSize: Theme.fCaption }
                    ProgressBar { visible: !app.terrainReady; value: app.overviewProgress; width: 200; height: 4
                        background: Rectangle { color: Theme.bg3; radius: 2 }
                        contentItem: Rectangle { width: parent.width * parent.visualPosition; height: 4; radius: 2; color: Theme.accent } } } }

            // legend (top-right)
            Rectangle { anchors.right: parent.right; anchors.top: parent.top; anchors.margins: Theme.s3; radius: Theme.rSm; color: Qt.alpha(Theme.bg1, 0.88); border.color: Theme.line
                width: lgRow.implicitWidth + Theme.s4 * 2; height: lgRow.implicitHeight + Theme.s3 * 2
                Column { id: lgRow; anchors.centerIn: parent; spacing: Theme.s2
                    Row { spacing: 6; Rectangle { width: 10; height: 10; radius: 2; color: Qt.alpha(Theme.bad, 0.7); anchors.verticalCenter: parent.verticalCenter }
                        Text { text: "steeper than limit"; color: Theme.textDim; font.pixelSize: Theme.fCaption } }
                    Row { spacing: 6; Rectangle { width: 10; height: 10; radius: 2; color: Qt.alpha(Theme.warn, 0.6); anchors.verticalCenter: parent.verticalCenter }
                        Text { text: "keep-out"; color: Theme.textDim; font.pixelSize: Theme.fCaption } }
                    Row { spacing: 6; Rectangle { width: 22; height: 10; radius: 2; anchors.verticalCenter: parent.verticalCenter
                            gradient: Gradient { orientation: Gradient.Horizontal; GradientStop { position: 0; color: "#6e40aa" } GradientStop { position: 0.5; color: "#28c8a0" } GradientStop { position: 1; color: "#fabe32" } } }
                        Text { text: "search order"; color: Theme.textDim; font.pixelSize: Theme.fCaption } }
                    Row { spacing: 6; Rectangle { width: 10; height: 10; radius: 2; color: "#0e1116"; border.color: Theme.line; anchors.verticalCenter: parent.verticalCenter }
                        Text { text: "no data"; color: Theme.textDim; font.pixelSize: Theme.fCaption } }
                } }

            // coordinates readout (bottom-left)
            Rectangle { x: Theme.s3; anchors.bottom: parent.bottom; anchors.bottomMargin: Theme.s3; radius: Theme.rSm; color: Qt.alpha(Theme.bg1, 0.88); border.color: Theme.line
                width: readout.implicitWidth + Theme.s4 * 2; height: 28
                Text { id: readout; anchors.centerIn: parent; text: "Move over the map"; color: Theme.textDim; font.family: "Menlo"; font.pixelSize: Theme.fCaption } }

            // zoom (bottom-right)
            Column { anchors.right: parent.right; anchors.bottom: parent.bottom; anchors.margins: Theme.s3; spacing: 1
                Rectangle { width: 36; height: 108; radius: Theme.rSm; color: Qt.alpha(Theme.bg1, 0.92); border.color: Theme.line
                    Column { anchors.centerIn: parent
                        IconBtn { icon: "plus"; tip: "Zoom in"; onClicked: map.zoomBy(1.6) }
                        IconBtn { icon: "minus"; tip: "Zoom out"; onClicked: map.zoomBy(1 / 1.6) }
                        IconBtn { icon: "fit"; tip: "Fit whole map"; onClicked: map.fit() } } } }

            // empty-state coach card
            Rectangle { id: coachCard; property bool dismissed: false
                visible: !dismissed && app.waypoints.length === 0 && app.terrainReady !== undefined; anchors.centerIn: parent; anchors.verticalCenterOffset: -60
                width: 330; height: coach.implicitHeight + Theme.s5 * 2; radius: Theme.rLg; color: Qt.alpha(Theme.bg1, 0.94); border.color: Theme.line
                IconBtn { icon: "close"; size: 26; tip: "Close these instructions"; anchors.top: parent.top; anchors.right: parent.right; anchors.margins: Theme.s2; z: 2; onClicked: coachCard.dismissed = true }
                Column { id: coach; anchors.centerIn: parent; width: parent.width - Theme.s5 * 2; spacing: Theme.s3
                    Text { text: "Plan a traverse"; color: Theme.text; font.pixelSize: Theme.fTitle; font.weight: Font.DemiBold }
                    Repeater { model: ["Scroll to zoom into an area (the green triangle is the rover).", "Choose the waypoint tool and click destinations in order.", "The planner searches live: watch it explore, then the route appears."]
                        Row { spacing: Theme.s3; width: parent.width
                            Rectangle { width: 22; height: 22; radius: 11; color: Theme.accentDim; border.color: Theme.accent
                                Text { anchors.centerIn: parent; text: index + 1; color: Theme.accent; font.pixelSize: 11; font.weight: Font.Bold } }
                            Text { text: modelData; color: Theme.textDim; font.pixelSize: Theme.fBody; wrapMode: Text.WordWrap; width: parent.width - 34 } } } } }

            // search replay controls (bottom-centre)
            Rectangle { visible: app.hasTrace; anchors.horizontalCenter: parent.horizontalCenter; anchors.bottom: parent.bottom; anchors.bottomMargin: 66
                width: Math.min(parent.width - 2 * Theme.s3 - 60, 700); height: 78; radius: Theme.rMd; color: Qt.alpha(Theme.bg1, 0.95); border.color: Theme.line
                ColumnLayout { anchors.fill: parent; anchors.margins: Theme.s3; spacing: Theme.s2
                    RowLayout { spacing: Theme.s2
                        IconBtn { icon: "restart"; size: 30; tip: "Replay the search"; onClicked: app.restartSearch() }
                        IconBtn { icon: app.playing ? "pause" : "play"; size: 30; tip: app.playing ? "Pause" : "Play"; onClicked: app.togglePlay() }
                        IconBtn { icon: "skip"; size: 30; tip: "Skip to the result"; onClicked: app.skipSearch() }
                        Slider { id: scrub; Layout.fillWidth: true; from: 0; to: Math.max(1, app.playTotal); value: app.playPos
                            onMoved: { if (app.playing) app.togglePlay(); app.playPos = value }
                            background: Rectangle { x: scrub.leftPadding; y: scrub.topPadding + scrub.availableHeight / 2 - 2; width: scrub.availableWidth; height: 4; radius: 2; color: Theme.bg3
                                Rectangle { width: scrub.visualPosition * parent.width; height: 4; radius: 2; color: Theme.accent } }
                            handle: Rectangle { x: scrub.leftPadding + scrub.visualPosition * (scrub.availableWidth - width); y: scrub.topPadding + scrub.availableHeight / 2 - height / 2
                                width: 14; height: 14; radius: 7; color: Theme.text; border.color: Theme.bg0; border.width: 2 } }
                        Seg { Layout.preferredWidth: 132; model: [{ value: "1", label: "1x" }, { value: "4", label: "4x" }, { value: "16", label: "16x" }]
                            current: String(app.playSpeed); onPicked: (v) => app.playSpeed = Number(v) }
                    }
                    RowLayout { spacing: Theme.s3
                        Text { text: app.traceInfo; color: Theme.textDim; font.pixelSize: Theme.fCaption; Layout.fillWidth: true; elide: Text.ElideRight }
                        Text { text: "Show search"; color: Theme.textDim; font.pixelSize: Theme.fCaption }
                        Rectangle { width: 30; height: 17; radius: 8.5; color: app.searchVisible ? Theme.accent : Theme.bg3
                            Rectangle { width: 11; height: 11; radius: 5.5; y: 3; x: app.searchVisible ? 16 : 3; color: app.searchVisible ? "#06121f" : Theme.textDim }
                            MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor; onClicked: app.searchVisible = !app.searchVisible } }
                    }
                } }
        }

        // ============================================================ right: results
        Rectangle {
            Layout.preferredWidth: 372; Layout.fillHeight: true; color: Theme.bg1
            Rectangle { anchors.left: parent.left; width: 1; height: parent.height; color: Theme.line }
            ScrollView {
                anchors.fill: parent; clip: true; contentWidth: availableWidth
                ColumnLayout {
                    width: parent.width - Theme.s4 * 2; x: Theme.s4; spacing: Theme.s3
                    Item { height: 1 }
                    Card { title: "Route summary"; subtitle: app.hasRoute ? (app.summary.mode ?? "") : "No route yet"
                        Text { visible: !app.hasRoute; Layout.fillWidth: true; wrapMode: Text.WordWrap; color: Theme.textFaint; font.pixelSize: Theme.fBody
                            text: app.waypoints.length ? "Waiting for the planner..." : "Add waypoints on the map to see distance, time and battery here." }
                        GridLayout { visible: app.hasRoute; columns: 2; columnSpacing: Theme.s2; rowSpacing: Theme.s2; Layout.fillWidth: true
                            StatTile { label: "Distance"; value: app.summary.distance ?? "" }
                            StatTile { label: "Travel time"; value: app.summary.time ?? "" }
                            StatTile { label: "Battery at end (est.)"; value: app.summary.endWh ?? ""; tone: app.summary.low ? "bad" : "" }
                            StatTile { label: "Lowest battery (est.)"; value: app.summary.minWh ?? ""; tone: app.summary.low ? "bad" : (app.summary.nearFloor ? "warn" : "") }
                            StatTile { label: "Nodes searched"; value: app.summary.expanded ?? "" }
                            StatTile { label: "Planning time"; value: app.summary.planMs ?? "" } }
                        Text { visible: app.hasRoute && (app.summary.cell ?? "") !== ""; Layout.fillWidth: true; wrapMode: Text.WordWrap; color: Theme.warn; font.pixelSize: Theme.fCaption
                            text: "Long route: planned on a coarser " + (app.summary.cell ?? "") + " grid, so slopes are smoothed. Zoom in and add waypoints for a finer plan." }
                    }
                    Rectangle { visible: app.alerts !== ""; Layout.fillWidth: true; implicitHeight: alertRow.implicitHeight + Theme.s3 * 2
                        radius: Theme.rMd; color: Theme.badDim; border.color: Theme.bad
                        RowLayout { id: alertRow; anchors.fill: parent; anchors.margins: Theme.s3; spacing: Theme.s3
                            Icon { name: "alert"; size: 18; color: Theme.bad; Layout.alignment: Qt.AlignTop }
                            Text { text: app.alerts; color: Theme.text; wrapMode: Text.WordWrap; font.pixelSize: Theme.fBody; Layout.fillWidth: true } } }
                    Card { title: "Legs"; visible: app.legs.length > 0
                        subtitle: app.orderInfo.visible ? "Fastest visiting order" : ""
                        Rectangle { visible: app.orderInfo.visible === true; Layout.fillWidth: true; implicitHeight: ordCol.implicitHeight + Theme.s3 * 2; radius: Theme.rSm; color: Theme.accentDim; border.color: Theme.accent
                            Column { id: ordCol; x: Theme.s3; y: Theme.s3; width: parent.width - 2 * Theme.s3; spacing: 4
                                Text { text: "Fastest order:  " + (app.orderInfo.fastestSeq || ""); color: Theme.text; font.pixelSize: Theme.fBody; font.weight: Font.DemiBold; wrapMode: Text.WordWrap; width: parent.width }
                                Text { text: app.orderInfo.fastest || ""; color: Theme.text; font.pixelSize: Theme.fCaption; width: parent.width }
                                Text { text: "As placed:  " + (app.orderInfo.placedSeq || ""); color: Theme.textDim; font.pixelSize: Theme.fBody; font.weight: Font.DemiBold; wrapMode: Text.WordWrap; width: parent.width }
                                Text { text: app.orderInfo.placed || ""; color: Theme.textDim; font.pixelSize: Theme.fCaption; width: parent.width }
                                Text { visible: (app.orderInfo.saving || "") !== ""; text: app.orderInfo.saving || ""; color: Theme.text; font.pixelSize: Theme.fCaption; wrapMode: Text.WordWrap; width: parent.width }
                                Toggle { visible: app.orderInfo.hasAlt === true; width: parent.width; label: "Show the as-placed route on the map"; hint: "Dashed grey line"; checked: app.showAlt; onToggled: (v) => app.showAlt = v }
                                Text { text: "Waypoint numbers stay as you placed them; the legs are listed in visiting order."; color: Theme.textFaint; font.pixelSize: Theme.fCaption; wrapMode: Text.WordWrap; width: parent.width } } }
                        Repeater { model: app.legs
                            Rectangle { Layout.fillWidth: true; implicitHeight: legCol.implicitHeight + Theme.s3 * 2; radius: Theme.rSm; color: Theme.bg0; border.color: modelData.ok ? Theme.lineSoft : Theme.bad
                                Rectangle { width: 3; height: parent.height - 12; radius: 1.5; x: 6; anchors.verticalCenter: parent.verticalCenter; color: modelData.ok ? Theme.legColor(index) : Theme.bad }
                                Column { id: legCol; x: 18; y: Theme.s3; width: parent.width - 28; spacing: 3
                                    Text { text: "Leg " + modelData.index + "  \u2192  waypoint " + modelData.target + (modelData.ok ? "" : "  ·  " + modelData.reject); color: modelData.ok ? Theme.text : Theme.bad; font.pixelSize: Theme.fBody; font.weight: Font.DemiBold }
                                    Text { visible: modelData.ok; width: parent.width; wrapMode: Text.WordWrap; color: Theme.textDim; font.pixelSize: Theme.fCaption
                                        text: modelData.dist + "  ·  " + modelData.time + "  ·  max slope " + modelData.slope + "  ·  battery " + modelData.battery + " Wh  ·  " + modelData.nodes + " nodes" }
                                    Text { visible: !modelData.ok; text: modelData.message; width: parent.width; wrapMode: Text.WordWrap; color: Theme.textDim; font.pixelSize: Theme.fCaption } } } }
                    }
                    Card { title: "Elevation profile"; subtitle: "Along the route"
                        ChartItem { backend: app; kind: "elevation"; Layout.fillWidth: true; Layout.preferredHeight: 150 } }
                    Card { title: "Battery used"; subtitle: "Cumulative energy drawn along the route (placeholder model)"
                        ChartItem { backend: app; kind: "used"; Layout.fillWidth: true; Layout.preferredHeight: 150 } }
                    Card { title: "Power draw"; subtitle: "Estimated watts along the route: climbs cost more (placeholder model)"
                        ChartItem { backend: app; kind: "power"; Layout.fillWidth: true; Layout.preferredHeight: 150 } }
                    Card { title: "Projected battery"; subtitle: "Model estimate with placeholder values, not a measurement"
                        ChartItem { backend: app; kind: "battery"; Layout.fillWidth: true; Layout.preferredHeight: 170 } }
                    Item { height: Theme.s3 }
                }
            }
        }
    }

    // ============================================================ toast
    Rectangle {
        id: toastBox; visible: false; z: 20; anchors.horizontalCenter: parent.horizontalCenter; anchors.top: parent.top; anchors.topMargin: Theme.s3
        radius: Theme.rMd; color: Theme.bg2; border.color: bad ? Theme.bad : Theme.line; property bool bad: false
        width: Math.min(parent.width * 0.6, tt.implicitWidth + 56); height: tt.implicitHeight + Theme.s3 * 2
        RowLayout { anchors.fill: parent; anchors.margins: Theme.s3; spacing: Theme.s3
            Icon { name: toastBox.bad ? "alert" : "check"; size: 16; color: toastBox.bad ? Theme.bad : Theme.ok; Layout.alignment: Qt.AlignTop }
            Text { id: tt; Layout.fillWidth: true; wrapMode: Text.WordWrap; color: Theme.text; font.pixelSize: Theme.fBody } }
        Timer { id: toastTimer; interval: 5000; onTriggered: toastBox.visible = false }
    }
    Connections { target: app
        function onToast(msg, bad) { tt.text = msg; toastBox.bad = bad; toastBox.visible = true; toastTimer.interval = bad ? 8000 : 3500; toastTimer.restart() } }

    FileDialog { id: exportDlg; title: "Export plan"; fileMode: FileDialog.SaveFile; nameFilters: ["Readable report (*.pdf)", "Samples CSV, spreadsheet (*.csv)", "Route JSON, full data (*.json)"]; defaultSuffix: "pdf"
        onAccepted: app.exportPlan(selectedFile.toString().replace("file://", "")) }
    FileDialog { id: importDlg; title: "Import plan"; fileMode: FileDialog.OpenFile; nameFilters: ["Route JSON (*.json)"]
        onAccepted: app.importPlan(selectedFile.toString().replace("file://", "")) }
}
