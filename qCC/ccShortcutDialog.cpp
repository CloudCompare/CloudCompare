// ##########################################################################
// #                                                                        #
// #                              CLOUDCOMPARE                              #
// #                                                                        #
// #  This program is free software; you can redistribute it and/or modify  #
// #  it under the terms of the GNU General Public License as published by  #
// #  the Free Software Foundation; version 2 or later of the License.      #
// #                                                                        #
// #  This program is distributed in the hope that it will be useful,       #
// #  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
// #  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the          #
// #  GNU General Public License for more details.                          #
// #                                                                        #
// #                   COPYRIGHT: CloudCompare project                      #
// #                                                                        #
// ##########################################################################

#include "ccShortcutDialog.h"

// Ui
#include <ui_shortcutEditDialog.h>
#include <ui_shortcutSettings.h>

// CCPluginAPI
#include <ccPersistentSettings.h>

// Qt
#include <QAction>
#include <QHash>
#include <QMessageBox>
#include <QRegularExpression>
#include <QSettings>

constexpr int ACTION_NAME_COLUMN  = 0;
constexpr int KEY_SEQUENCE_COLUMN = 1;

ccShortcutEditDialog::ccShortcutEditDialog(QWidget* parent)
    : QDialog(parent)
    , m_ui(std::make_unique<Ui::ShortcutEditDialog>())
{
	m_ui->setupUi(this);
	connect(m_ui->clearButton, &QPushButton::clicked, m_ui->keySequenceEdit, &QKeySequenceEdit::clear);
}

ccShortcutEditDialog::~ccShortcutEditDialog() = default;

QKeySequence ccShortcutEditDialog::keySequence() const
{
	return m_ui->keySequenceEdit->keySequence();
}

void ccShortcutEditDialog::setKeySequence(const QKeySequence& sequence) const
{
	m_ui->keySequenceEdit->setKeySequence(sequence);
}

int ccShortcutEditDialog::exec()
{
	m_ui->keySequenceEdit->setFocus();
	return QDialog::exec();
}

ccShortcutDialog::ccShortcutDialog(const QList<QAction*>& actions, QWidget* parent)
    : QDialog(parent)
    , m_ui(std::make_unique<Ui::ShortcutDialog>())
{
	m_ui->setupUi(this);
	m_ui->tableWidget->setRowCount(actions.count());
	m_ui->tableWidget->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
	m_ui->tableWidget->setSelectionBehavior(QAbstractItemView::SelectRows);

	connect(m_ui->tableWidget, &QTableWidget::itemDoubleClicked, this, &ccShortcutDialog::handleDoubleClick);

	int row = 0;
	for (QAction* action : actions)
	{
		auto* actionWidget = new QTableWidgetItem(action->icon(), GetDisplayName(action));
		actionWidget->setFlags(actionWidget->flags() & ~Qt::ItemIsEditable);
		m_ui->tableWidget->setItem(row, ACTION_NAME_COLUMN, actionWidget);

		auto* shortcutWidget = new QTableWidgetItem(action->shortcut().toString());
		shortcutWidget->setFlags(actionWidget->flags() & ~Qt::ItemIsEditable);
		shortcutWidget->setData(Qt::UserRole, QVariant::fromValue(action));
		m_ui->tableWidget->setItem(row, KEY_SEQUENCE_COLUMN, shortcutWidget);
		row += 1;
	}
}

ccShortcutDialog::~ccShortcutDialog() = default;

QString ccShortcutDialog::GetDisplayName(const QAction* action)
{
	// '(&X)' is removed (translated texts), '&&' becomes '&' and '&X' becomes 'X'.
	// An ampersand followed by a space is a real one (e.g. 'Zoom & Center').
	static const QRegularExpression mnemonicFilter(R"(\s*\(&[^&\s]\)|&(&|(?=\S)))");

	return action->text().replace(mnemonicFilter, "\\1");
}

void ccShortcutDialog::restoreShortcutsFromQSettings() const
{
	QSettings settings;
	settings.beginGroup(ccPS::Shortcuts());

	// older versions saved the shortcuts under the action text, which several actions can share
	QHash<QString, int> textCount;
	for (int i = 0; i < m_ui->tableWidget->rowCount(); i++)
	{
		textCount[m_ui->tableWidget->item(i, KEY_SEQUENCE_COLUMN)->data(Qt::UserRole).value<QAction*>()->text()]++;
	}

	for (int i = 0; i < m_ui->tableWidget->rowCount(); i++)
	{
		QTableWidgetItem* item   = m_ui->tableWidget->item(i, KEY_SEQUENCE_COLUMN);
		auto*             action = item->data(Qt::UserRole).value<QAction*>();

		QString key = action->objectName();
		if (!settings.contains(key) && textCount.value(action->text()) == 1)
		{
			key = action->text();
		}

		if (settings.contains(key))
		{
			const QKeySequence defaultValue;
			const auto         sequence = settings.value(key, defaultValue).value<QKeySequence>();

			item->setText(sequence.toString());
			action->setShortcut(sequence);
		}
	}
	settings.endGroup();
}

const QAction* ccShortcutDialog::checkConflict(const QKeySequence& sequence) const
{
	for (int i = 0; i < m_ui->tableWidget->rowCount(); i++)
	{
		const QTableWidgetItem* item   = m_ui->tableWidget->item(i, 1);
		const auto*             action = item->data(Qt::UserRole).value<QAction*>();
		if (action->shortcut() == sequence)
		{
			return action;
		}
	}

	return nullptr;
}

void ccShortcutDialog::handleDoubleClick(QTableWidgetItem* item)
{
	if (!item)
	{
		return;
	}

	if (item->column() != KEY_SEQUENCE_COLUMN)
	{
		item = m_ui->tableWidget->item(item->row(), KEY_SEQUENCE_COLUMN);
	}
	auto* action = item->data(Qt::UserRole).value<QAction*>();

	// Editor modal windows
	ccShortcutEditDialog editDialog(this);
	editDialog.setKeySequence(action->shortcut());

	if (editDialog.exec() == Rejected)
	{
		return;
	}

	const QKeySequence keySequence = editDialog.keySequence();
	if (keySequence == action->shortcut())
	{
		// User did not change it
		return;
	}

	if (!keySequence.isEmpty())
	{
		const QAction* conflict = checkConflict(keySequence);
		if (conflict)
		{
			QMessageBox::critical(
			    this,
			    "Shortcut conflict",
			    QString("The shortcut entered would conflict with the one for `%1`").arg(GetDisplayName(conflict)));
			return;
		}
	}

	item->setText(keySequence.toString());
	action->setShortcut(keySequence);

	QSettings settings;
	settings.beginGroup(ccPS::Shortcuts());
	settings.setValue(action->objectName(), keySequence);
}
