import QtQuick

// Status pill: dot + label. Colour is never the only signal (the text carries the state).
Rectangle {
    id: b
    property string text: ""
    property color tone: Theme.textDim
    height: 24; radius: 12; color: Qt.alpha(tone, 0.12); border.color: Qt.alpha(tone, 0.45)
    implicitWidth: row.implicitWidth + 20
    Row { id: row; anchors.centerIn: parent; spacing: 6
        Rectangle { width: 7; height: 7; radius: 3.5; color: b.tone; anchors.verticalCenter: parent.verticalCenter }
        Text { text: b.text; color: Theme.text; font.pixelSize: Theme.fBody; anchors.verticalCenter: parent.verticalCenter } }
}
