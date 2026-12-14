import QtQuick
import QtQuick.Layouts

// Label + compact stepper field with a unit suffix.
RowLayout {
    id: f
    property string label: ""
    property string unit: ""
    property real value: 0
    property real from: 0
    property real to: 100
    property real step: 1
    property string zeroText: ""   // shown instead of "0 unit" when the value is 0 (e.g. "Auto")
    readonly property string shown: (value === 0 && zeroText) ? zeroText : Math.round(value * 10) / 10 + (unit ? " " + unit : "")
    signal edited(real v)
    Layout.fillWidth: true; spacing: Theme.s3
    Text { text: f.label; color: Theme.text; font.pixelSize: Theme.fBody; Layout.fillWidth: true; elide: Text.ElideRight }
    Rectangle {
        Layout.preferredWidth: 112; implicitHeight: 28; radius: Theme.rSm; color: Theme.bg0; border.color: input.activeFocus ? Theme.accent : Theme.line
        Row { anchors.fill: parent
            Rectangle { width: 26; height: parent.height; color: dn.containsMouse ? Theme.bg3 : "transparent"; radius: Theme.rSm
                Icon { anchors.centerIn: parent; name: "minus"; size: 12; color: Theme.textDim }
                MouseArea { id: dn; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor; onClicked: f.edited(Math.max(f.from, f.value - f.step)) } }
            Item { width: parent.width - 52; height: parent.height
                TextInput { id: input; anchors.centerIn: parent; width: parent.width - 6; horizontalAlignment: TextInput.AlignHCenter
                    text: f.shown; color: Theme.text; font.pixelSize: Theme.fBody; selectByMouse: true
                    validator: DoubleValidator { bottom: f.from; top: f.to }
                    onEditingFinished: { const v = parseFloat(text); if (!isNaN(v)) f.edited(Math.min(f.to, Math.max(f.from, v))); text = Qt.binding(() => f.shown) }
                    onActiveFocusChanged: if (activeFocus) selectAll() } }
            Rectangle { width: 26; height: parent.height; color: up.containsMouse ? Theme.bg3 : "transparent"; radius: Theme.rSm
                Icon { anchors.centerIn: parent; name: "plus"; size: 12; color: Theme.textDim }
                MouseArea { id: up; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor; onClicked: f.edited(Math.min(f.to, f.value + f.step)) } }
        }
    }
}
