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
// #          COPYRIGHT: CloudCompare project                               #
// #                                                                        #
// ##########################################################################

#include "ccViewerApplication.h"

#include "ccviewer.h"

#include <QFileOpenEvent>
#include <QtGlobal>

#ifdef CC_APP_VERSION
#define CC_APP_VERSION_STR CC_APP_VERSION
#else
#define CC_APP_VERSION_STR "1.42.1.alpha Zaporijia"
#endif

#ifdef CC_APP_BUILD_DATE
#define CC_APP_BUILD_DATE_STR CC_APP_BUILD_DATE
#else
#define CC_APP_BUILD_DATE_STR __DATE__
#endif

ccViewerApplication::ccViewerApplication(int& argc, char** argv, bool isCommandLine)
    : ccApplicationBase(argc, argv, isCommandLine, QString(QStringLiteral("%1 (%2)").arg(CC_APP_VERSION_STR, CC_APP_BUILD_DATE_STR)))
{
	setApplicationName("CloudCompareViewer");
}

void ccViewerApplication::setViewer(ccViewer* inViewer)
{
	mViewer = inViewer;
}

bool ccViewerApplication::event(QEvent* inEvent)
{
	switch (inEvent->type())
	{
	case QEvent::FileOpen:
	{
		QString filename = static_cast<QFileOpenEvent*>(inEvent)->file();

		// when ccViewer is launched by opening a file, this event may arrive before the viewer is set
		if (mViewer == nullptr)
		{
			mPendingFiles << filename;
			return true;
		}

		mViewer->addToDB({filename});
		return true;
	}

	default:
		break;
	}

	return ccApplicationBase::event(inEvent);
}

void ccViewerApplication::openPendingFiles()
{
	if (mViewer == nullptr || mPendingFiles.isEmpty())
	{
		return;
	}

	QStringList filenames = mPendingFiles;
	mPendingFiles.clear();

	mViewer->addToDB(filenames);
}
