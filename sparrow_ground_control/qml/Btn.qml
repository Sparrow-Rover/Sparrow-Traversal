import QtQuick
import QtQuick.Layouts

// Text button. kind: "primary" | "ghost" | "danger"
Rectangle {
    id: b
    property string text: ""
    property string icon: ""
    property string kind: "ghost"
    signal clicked()
    Layout.preferredHeight: 32
    implicitWidth: row.implicitWidth + Theme.s4 * 2; implicitHeight: 32; radius: Theme.rSm
    readonly property color fg: kind === "primary" ? "#06121f" : (kind === "danger" ? "#ffffff" : Theme.text)
    color: kind === "primary" ? (ma.containsMouse ? "#6aadff" : Theme.accent)
         : kind === "danger" ? (ma.containsMouse ? "#c0392f" : "#a8261d") : (ma.containsMouse ? Theme.bg3 : Theme.bg2)
    border.color: kind === "ghost" ? Theme.line : "transparent"
    opacity: enabled ? 1 : 0.4
    Row { id: row; anchors.centerIn: parent; spacing: 6
        Icon { visible: b.icon !== ""; name: b.icon; size: 15; color: b.fg; anchors.verticalCenter: parent.verticalCenter }
        Text { text: b.text; color: b.fg; font.pixelSize: Theme.fBody; font.weight: Font.DemiBold; anchors.verticalCenter: parent.verticalCenter } }
    MouseArea { id: ma; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor; onClicked: if (b.enabled) b.clicked() }
}
