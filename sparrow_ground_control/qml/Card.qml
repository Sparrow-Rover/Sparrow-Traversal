import QtQuick
import QtQuick.Layouts

// A titled surface that groups one concern. Content goes in the default slot.
Rectangle {
    id: card
    property string title: ""
    property string subtitle: ""
    property alias trailing: trailingSlot.data
    default property alias content: body.data
    Layout.fillWidth: true
    implicitHeight: col.implicitHeight + Theme.s4 * 2
    radius: Theme.rMd; color: Theme.bg2; border.color: Theme.lineSoft
    ColumnLayout {
        id: col
        anchors { left: parent.left; right: parent.right; top: parent.top; margins: Theme.s4 }
        spacing: Theme.s3
        RowLayout {
            visible: card.title !== ""
            Layout.fillWidth: true
            ColumnLayout { spacing: 1
                Text { text: card.title; color: Theme.text; font.pixelSize: Theme.fBodyL; font.weight: Font.DemiBold }
                Text { visible: card.subtitle !== ""; text: card.subtitle; color: Theme.textFaint; font.pixelSize: Theme.fCaption }
            }
            Item { Layout.fillWidth: true }
            Row { id: trailingSlot; spacing: Theme.s2 }
        }
        ColumnLayout { id: body; Layout.fillWidth: true; spacing: Theme.s3 }
    }
}
