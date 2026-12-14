import QtQuick
import QtQuick.Layouts

// Labelled on/off switch.
RowLayout {
    id: t
    property string label: ""
    property string hint: ""
    property bool checked: false
    signal toggled(bool value)
    Layout.fillWidth: true; spacing: Theme.s3
    ColumnLayout { Layout.fillWidth: true; spacing: 1
        Text { text: t.label; color: Theme.text; font.pixelSize: Theme.fBody; Layout.fillWidth: true; elide: Text.ElideRight }
        Text { visible: t.hint !== ""; text: t.hint; color: Theme.textFaint; font.pixelSize: Theme.fCaption; wrapMode: Text.WordWrap; Layout.fillWidth: true }
    }
    Rectangle {
        width: 34; height: 20; radius: 10; color: t.checked ? Theme.accent : Theme.bg3; border.color: t.checked ? Theme.accent : Theme.line
        Rectangle { width: 14; height: 14; radius: 7; y: 3; x: t.checked ? 17 : 3; color: t.checked ? "#06121f" : Theme.textDim
            Behavior on x { NumberAnimation { duration: 110 } } }
        MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor; onClicked: t.toggled(!t.checked) }
    }
}
