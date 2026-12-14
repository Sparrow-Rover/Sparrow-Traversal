import QtQuick
import QtQuick.Layouts

// Segmented control. model: [{value, label, icon?}]
Rectangle {
    id: seg
    property var model: []
    property string current: ""
    signal picked(string value)
    Layout.fillWidth: true
    implicitHeight: 32; radius: Theme.rSm; color: Theme.bg0; border.color: Theme.line
    Row {
        anchors.fill: parent; anchors.margins: 2; spacing: 2
        Repeater {
            model: seg.model
            Rectangle {
                width: (seg.width - 4 - (seg.model.length - 1) * 2) / seg.model.length; height: parent.height
                radius: Theme.rSm - 2
                color: seg.current === modelData.value ? Theme.accent : (ma.containsMouse ? Theme.bg3 : "transparent")
                Row { anchors.centerIn: parent; spacing: 6
                    Icon { visible: modelData.icon !== undefined; name: modelData.icon || ""; size: 14
                        color: seg.current === modelData.value ? "#06121f" : Theme.textDim; anchors.verticalCenter: parent.verticalCenter }
                    Text { text: modelData.label; font.pixelSize: Theme.fBody; font.weight: Font.Medium; anchors.verticalCenter: parent.verticalCenter
                        color: seg.current === modelData.value ? "#06121f" : Theme.textDim } }
                MouseArea { id: ma; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor; onClicked: seg.picked(modelData.value) }
            }
        }
    }
}
