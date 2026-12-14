import QtQuick
import QtQuick.Controls

// Square icon button with tooltip; `active` highlights a selected tool.
Rectangle {
    id: b
    property string icon: ""
    property string tip: ""
    property bool active: false
    property real size: 36
    property color tone: Theme.textDim
    signal clicked()
    width: size; height: size; radius: Theme.rSm
    color: active ? Theme.accentDim : (ma.containsMouse ? Theme.bg3 : "transparent")
    border.color: active ? Theme.accent : "transparent"
    opacity: enabled ? 1 : 0.4
    Icon { anchors.centerIn: parent; name: b.icon; size: 18; color: b.active ? Theme.accent : b.tone }
    MouseArea { id: ma; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor; onClicked: b.clicked() }
    ToolTip.visible: ma.containsMouse && tip !== ""; ToolTip.text: tip; ToolTip.delay: 350
}
