// qCC_db
#include <cc2DLabel.h>
#include <ccHObject.h>
#include <ccPointCloud.h>

// qCC_io
#include <AsciiFilter.h>
#include <FileIOFilter.h>

// Qt
#include <QFile>
#include <QObject>
#include <QStringEncoder>
#include <QTemporaryDir>
#include <QTest>
#include <QTextStream>

static constexpr unsigned PointCount = 5;

//! Returns the content of a small ASCII file (one 'X Y Z' point per line) with the given line ending
static QByteArray CreateContent(const QByteArray& lineEnding)
{
	QByteArray content;
	for (unsigned i = 0; i < PointCount; ++i)
	{
		content += QByteArray::number(1.5 + i) + ' ' + QByteArray::number(10.0 + i) + ' ' + QByteArray::number(-1.0 - 2.25 * i) + lineEnding;
	}
	return content;
}

static constexpr unsigned WidePointCount = 4;

//! Returns the value of a column in a wide ASCII file (non-integer and above 1, so that no column is detected as a color or a normal)
static double WideValue(unsigned row, unsigned column)
{
	return 1000.0 * (row + 1) + column + 0.5;
}

//! Returns the content of a wide ASCII file: a header line ('X Y Z' then scalar field names), then one point per line
static QByteArray CreateWideContent(unsigned columnCount)
{
	QByteArray content = "//X Y Z";
	for (unsigned j = 3; j < columnCount; ++j)
	{
		content += " f" + QByteArray::number(j);
	}
	content += '\n';
	for (unsigned i = 0; i < WidePointCount; ++i)
	{
		for (unsigned j = 0; j < columnCount; ++j)
		{
			content += (j == 0 ? "" : " ") + QByteArray::number(WideValue(i, j));
		}
		content += '\n';
	}
	return content;
}

//! Gives access to the loading of an ASCII stream with known columns (without the dialog)
class FormattedAsciiFilter : public AsciiFilter
{
  public:
	using AsciiFilter::loadCloudFromFormatedAsciiStream;
};

//! Loads ASCII content with known columns, from a file or from memory
static CC_FILE_ERROR LoadFormatted(const QByteArray& content,
                                   const QList<int>& columns,
                                   char              separator,
                                   bool              commaAsDecimal,
                                   unsigned          skipLines,
                                   bool              fromFile,
                                   ccHObject&        container)
{
	AsciiOpenDlg::Sequence sequence;
	for (int type : columns)
	{
		sequence.emplace_back(static_cast<CC_ASCII_OPEN_DLG_TYPES>(type), type == ASCII_OPEN_DLG_Scalar ? QString("sf") : QString());
	}

	FileIOFilter::LoadParameters loadParams;
	CCVector3d                   shift(0, 0, 0);
	bool                         shiftEnabled = false;
	loadParams.alwaysDisplayLoadDialog        = false;
	loadParams.shiftHandlingMode              = ccGlobalShiftManager::Mode::NO_DIALOG;
	loadParams._coordinatesShiftEnabled       = &shiftEnabled;
	loadParams._coordinatesShift              = &shift;

	const unsigned approximateLineCount = static_cast<unsigned>(content.count('\n')) + 1;
	const unsigned maxCloudSize         = 10000000;

	FormattedAsciiFilter filter;
	if (fromFile)
	{
		QTemporaryDir dir;
		QFile         file(dir.filePath("cloud.txt"));
		if (!file.open(QFile::WriteOnly) || file.write(content) != content.size())
		{
			return CC_FERR_WRITING;
		}
		file.close();
		if (!file.open(QFile::ReadOnly))
		{
			return CC_FERR_READING;
		}
		QTextStream stream(&file);
		return filter.loadCloudFromFormatedAsciiStream(stream, "cloud.txt", container, sequence, separator, commaAsDecimal, approximateLineCount, content.size(), maxCloudSize, skipLines, 1.0, loadParams);
	}

	QTextStream stream(content);
	return filter.loadCloudFromFormatedAsciiStream(stream, "data", container, sequence, separator, commaAsDecimal, approximateLineCount, content.size(), maxCloudSize, skipLines, 1.0, loadParams);
}

//! Returns the loaded cloud (if there is exactly one)
static ccPointCloud* GetCloud(ccHObject& container)
{
	ccHObject::Container clouds;
	container.filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
	return clouds.size() == 1 ? static_cast<ccPointCloud*>(clouds.front()) : nullptr;
}

//! Returns the coordinates of a point as text (to compare points)
static QString ToString(const CCVector3& P)
{
	return QString("%1 %2 %3").arg(P.x).arg(P.y).arg(P.z);
}

static const QList<int> XYZ{ASCII_OPEN_DLG_X, ASCII_OPEN_DLG_Y, ASCII_OPEN_DLG_Z};

// Loads ASCII files and data without the dialog
class TestAsciiFilter : public QObject
{
	Q_OBJECT
  private slots:

	// Loads the same points with each line ending style, from a file and from memory
	// (legacy Mac files use a lone CR)
	void lineEndings_data()
	{
		QTest::addColumn<QByteArray>("lineEnding");
		QTest::addColumn<bool>("fromFile");

		QTest::newRow("LF file") << QByteArray("\n") << true;
		QTest::newRow("CRLF file") << QByteArray("\r\n") << true;
		QTest::newRow("CR file") << QByteArray("\r") << true;
		QTest::newRow("LF data") << QByteArray("\n") << false;
		QTest::newRow("CRLF data") << QByteArray("\r\n") << false;
		QTest::newRow("CR data") << QByteArray("\r") << false;
	}

	void lineEndings()
	{
		QFETCH(QByteArray, lineEnding);
		QFETCH(bool, fromFile);

		const QByteArray content = CreateContent(lineEnding);

		AsciiFilter                  filter;
		ccHObject                    container;
		FileIOFilter::LoadParameters loadParams;
		CCVector3d                   shift(0, 0, 0);
		bool                         shiftEnabled = false;
		loadParams.alwaysDisplayLoadDialog        = false;
		loadParams.shiftHandlingMode              = ccGlobalShiftManager::Mode::NO_DIALOG;
		loadParams._coordinatesShiftEnabled       = &shiftEnabled;
		loadParams._coordinatesShift              = &shift;

		if (fromFile)
		{
			QTemporaryDir dir;
			QVERIFY(dir.isValid());
			const QString filename = dir.filePath("cloud.txt");
			QFile         file(filename);
			QVERIFY(file.open(QFile::WriteOnly)); // no QIODevice::Text flag: the line endings are written as they are
			QCOMPARE(file.write(content), static_cast<qint64>(content.size()));
			file.close();
			QCOMPARE(filter.loadFile(filename, container, loadParams), CC_FERR_NO_ERROR);
		}
		else
		{
			QCOMPARE(filter.loadAsciiData(content, "data", container, loadParams), CC_FERR_NO_ERROR);
		}

		ccHObject::Container clouds;
		container.filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		QCOMPARE(clouds.size(), static_cast<size_t>(1));
		ccPointCloud* cloud = static_cast<ccPointCloud*>(clouds.front());

		QCOMPARE(cloud->size(), PointCount);
		for (unsigned i = 0; i < PointCount; ++i)
		{
			const CCVector3* P = cloud->getPoint(i);
			QCOMPARE(P->x, static_cast<PointCoordinateType>(1.5 + i));
			QCOMPARE(P->y, static_cast<PointCoordinateType>(10.0 + i));
			QCOMPARE(P->z, static_cast<PointCoordinateType>(-1.0 - 2.25 * i));
		}
	}

	// Loads a file with many columns without the dialog (as the command line does): every column is kept
	void wideFile_data()
	{
		QTest::addColumn<unsigned>("columnCount");

		QTest::newRow("512 columns") << 512u;
		QTest::newRow("600 columns") << 600u;
	}

	void wideFile()
	{
		QFETCH(unsigned, columnCount);

		AsciiFilter                  filter;
		ccHObject                    container;
		FileIOFilter::LoadParameters loadParams;
		CCVector3d                   shift(0, 0, 0);
		bool                         shiftEnabled = false;
		loadParams.alwaysDisplayLoadDialog        = false;
		loadParams.shiftHandlingMode              = ccGlobalShiftManager::Mode::NO_DIALOG;
		loadParams._coordinatesShiftEnabled       = &shiftEnabled;
		loadParams._coordinatesShift              = &shift;
		QCOMPARE(filter.loadAsciiData(CreateWideContent(columnCount), "data", container, loadParams), CC_FERR_NO_ERROR);

		ccHObject::Container clouds;
		container.filterChildren(clouds, true, CC_TYPES::POINT_CLOUD, true);
		QCOMPARE(clouds.size(), static_cast<size_t>(1));
		ccPointCloud* cloud = static_cast<ccPointCloud*>(clouds.front());

		QCOMPARE(cloud->size(), WidePointCount);
		QCOMPARE(cloud->getNumberOfScalarFields(), columnCount - 3);

		// the last column
		const unsigned lastColumn = columnCount - 1;
		int            sfIndex    = cloud->getScalarFieldIndexByName("f" + std::to_string(lastColumn));
		QVERIFY(sfIndex >= 0);
		CCCoreLib::ScalarField::Shared sf = cloud->getScalarField(sfIndex);
		for (unsigned i = 0; i < WidePointCount; ++i)
		{
			QCOMPARE(sf->getValue(i), static_cast<ScalarType>(WideValue(i, lastColumn)));
		}
	}

	// Reads numbers written in various forms (a line with a rejected coordinate is skipped)
	void numberForms_data()
	{
		QTest::addColumn<QByteArray>("number");
		QTest::addColumn<bool>("commaAsDecimal");
		QTest::addColumn<bool>("valid");
		QTest::addColumn<double>("value");

		QTest::newRow("integer") << QByteArray("12") << false << true << 12.0;
		QTest::newRow("decimal") << QByteArray("-3.25") << false << true << -3.25;
		QTest::newRow("no integer part") << QByteArray("-.5") << false << true << -0.5;
		QTest::newRow("no fractional part") << QByteArray("5.") << false << true << 5.0;
		QTest::newRow("exponent") << QByteArray("1.5e3") << false << true << 1500.0;
		QTest::newRow("signed exponent") << QByteArray("2.5E-01") << false << true << 0.25;
		QTest::newRow("leading zeros") << QByteArray("007.50") << false << true << 7.5;
		QTest::newRow("plus sign") << QByteArray("+1.5") << false << true << 1.5;
		QTest::newRow("group separator") << QByteArray("1,234.5") << false << true << 1234.5;
		QTest::newRow("comma as decimal") << QByteArray("-1,25") << true << true << -1.25;
		QTest::newRow("comma as decimal, exponent") << QByteArray("1,5e2") << true << true << 150.0;
		QTest::newRow("point with comma as decimal") << QByteArray("1.5") << true << false << 0.0;
		QTest::newRow("text") << QByteArray("abc") << false << false << 0.0;
		QTest::newRow("two points") << QByteArray("1.2.3") << false << false << 0.0;
		QTest::newRow("no exponent digits") << QByteArray("1e") << false << false << 0.0;
		QTest::newRow("hexadecimal") << QByteArray("0x10") << false << false << 0.0;
		QTest::newRow("overflow") << QByteArray("1e400") << false << false << 0.0;
		QTest::newRow("underflow") << QByteArray("1e-400") << false << false << 0.0;
	}

	void numberForms()
	{
		QFETCH(QByteArray, number);
		QFETCH(bool, commaAsDecimal);
		QFETCH(bool, valid);
		QFETCH(double, value);

		// the number in each column, then a regular point
		const QByteArray content = number + ' ' + number + ' ' + number + "\n1 2 3\n";

		for (bool fromFile : {true, false})
		{
			ccHObject container;
			QCOMPARE(LoadFormatted(content, XYZ, ' ', commaAsDecimal, 0, fromFile, container), CC_FERR_NO_ERROR);
			ccPointCloud* cloud = GetCloud(container);
			QVERIFY(cloud);

			QCOMPARE(cloud->size(), valid ? 2u : 1u);
			if (valid)
			{
				const CCVector3* P = cloud->getPoint(0);
				QCOMPARE(P->x, static_cast<PointCoordinateType>(value));
				QCOMPARE(P->y, static_cast<PointCoordinateType>(value));
				QCOMPARE(P->z, static_cast<PointCoordinateType>(value));
			}
		}
	}

	// Loads the same two points written with various separators, spaces and encodings
	void lineFormats_data()
	{
		QTest::addColumn<QByteArray>("content");
		QTest::addColumn<char>("separator");
		QTest::addColumn<bool>("commaAsDecimal");

		QTest::newRow("spaces") << QByteArray(" \t1.5\t 2   3  \n4\v5\f6.5\n") << ' ' << false;
		QTest::newRow("blank lines and comments") << QByteArray("// X Y Z\n\n1.5 2 3\n \t \n// 7 8 9\n4 5 6.5") << ' ' << false;
		QTest::newRow("comma") << QByteArray("1.5,2,3\n 4 , 5 ,6.5 \n") << ',' << false;
		QTest::newRow("semicolon, comma as decimal") << QByteArray("1,5;2;3\n4 ; 5 ; 6,5\n") << ';' << true;
		QTest::newRow("tabs (as spaces)") << QByteArray("1.5\t2\t3\n4\t5\t6.5\n") << ' ' << false;
		QTest::newRow("UTF-8 BOM") << QByteArray("\xEF\xBB\xBF"
		                                         "1.5 2 3\n4 5 6.5\n")
		                           << ' ' << false;
		QTest::newRow("non-ASCII spaces") << QByteArray("1.5\xC2\xA0"
		                                                "2 3\n4 5\xE2\x80\x83"
		                                                "6.5\n")
		                                  << ' ' << false;
		QTest::newRow("non-ASCII comment") << QByteArray("// \xC3\xA9t\xC3\xA9\n1.5 2 3\n4 5 6.5\n") << ' ' << false;

		QStringEncoder toUtf16(QStringConverter::Utf16LE, QStringConverter::Flag::WriteBom);
		QTest::newRow("UTF-16 BOM") << QByteArray(toUtf16(QString("1.5 2 3\n4 5 6.5\n"))) << ' ' << false;
	}

	void lineFormats()
	{
		QFETCH(QByteArray, content);
		QFETCH(char, separator);
		QFETCH(bool, commaAsDecimal);

		for (bool fromFile : {true, false})
		{
			ccHObject container;
			QCOMPARE(LoadFormatted(content, XYZ, separator, commaAsDecimal, 0, fromFile, container), CC_FERR_NO_ERROR);
			ccPointCloud* cloud = GetCloud(container);
			QVERIFY(cloud);

			QCOMPARE(cloud->size(), 2u);
			QCOMPARE(ToString(*cloud->getPoint(0)), QString("1.5 2 3"));
			QCOMPARE(ToString(*cloud->getPoint(1)), QString("4 5 6.5"));
		}
	}

	// Loads colors, a scalar field and labels (with ASCII and non-ASCII lines)
	void attributes()
	{
		const QByteArray content = "1,2,3,255,0,128,0.5,first   point\n"
		                           "4,5,6,+7,12,13,-2.5e-1,\xC3\xA9t\xC3\xA9   label\n";
		const QList<int> columns{ASCII_OPEN_DLG_X, ASCII_OPEN_DLG_Y, ASCII_OPEN_DLG_Z, ASCII_OPEN_DLG_R, ASCII_OPEN_DLG_G, ASCII_OPEN_DLG_B, ASCII_OPEN_DLG_Scalar, ASCII_OPEN_DLG_Label};

		for (bool fromFile : {true, false})
		{
			ccHObject container;
			QCOMPARE(LoadFormatted(content, columns, ',', false, 0, fromFile, container), CC_FERR_NO_ERROR);
			ccPointCloud* cloud = GetCloud(container);
			QVERIFY(cloud);
			QCOMPARE(cloud->size(), 2u);

			QVERIFY(cloud->hasColors());
			QCOMPARE(cloud->getPointColor(0), ccColor::Rgba(255, 0, 128, ccColor::MAX));
			QCOMPARE(cloud->getPointColor(1), ccColor::Rgba(7, 12, 13, ccColor::MAX));

			QCOMPARE(cloud->getNumberOfScalarFields(), 1u);
			CCCoreLib::ScalarField::Shared sf = cloud->getScalarField(0);
			QCOMPARE(sf->getValue(0), static_cast<ScalarType>(0.5));
			QCOMPARE(sf->getValue(1), static_cast<ScalarType>(-0.25));

			ccHObject::Container labels;
			cloud->filterChildren(labels, false, CC_TYPES::LABEL_2D, true);
			QCOMPARE(labels.size(), static_cast<size_t>(2));
			QCOMPARE(labels[0]->getName(), QString("first point"));
			QCOMPARE(labels[1]->getName(), QString::fromUtf8("\xC3\xA9t\xC3\xA9 label"));
		}
	}

	// Skips the first lines (empty lines are not counted), even more lines than the file has
	void skippedLines_data()
	{
		QTest::addColumn<unsigned>("skipLines");
		QTest::addColumn<unsigned>("pointCount");

		QTest::newRow("header lines") << 2u << 2u;
		QTest::newRow("more lines than the file") << 10u << 0u;
	}

	void skippedLines()
	{
		QFETCH(unsigned, skipLines);
		QFETCH(unsigned, pointCount);

		const QByteArray content = "first header\n\n\nsecond header\n1 2 3\n4 5 6\n";

		for (bool fromFile : {true, false})
		{
			ccHObject container;
			QCOMPARE(LoadFormatted(content, XYZ, ' ', false, skipLines, fromFile, container), CC_FERR_NO_ERROR);
			ccPointCloud* cloud = GetCloud(container);
			QVERIFY(cloud);
			QCOMPARE(cloud->size(), pointCount);
		}
	}

	// Loads more data than the reading buffer holds, with a line longer than this buffer
	void largeFile_data()
	{
		QTest::addColumn<QByteArray>("lineEnding");

		QTest::newRow("LF") << QByteArray("\n");
		QTest::newRow("CRLF") << QByteArray("\r\n");
	}

	void largeFile()
	{
		QFETCH(QByteArray, lineEnding);

		const unsigned pointCount = 200000;
		const unsigned longLine   = pointCount / 2;
		auto           expected   = [](unsigned i)
		{ return CCVector3(static_cast<PointCoordinateType>(i % 1000) + 0.25f, -static_cast<PointCoordinateType>(i / 1000), static_cast<PointCoordinateType>(i % 7)); };

		QByteArray content;
		for (unsigned i = 0; i < pointCount; ++i)
		{
			if (i == longLine)
			{
				content += QByteArray(3 * 1024 * 1024, ' ');
			}
			const CCVector3 P = expected(i);
			content += QByteArray::number(P.x) + ' ' + QByteArray::number(P.y) + ' ' + QByteArray::number(P.z) + lineEnding;
		}

		for (bool fromFile : {true, false})
		{
			ccHObject container;
			QCOMPARE(LoadFormatted(content, XYZ, ' ', false, 0, fromFile, container), CC_FERR_NO_ERROR);
			ccPointCloud* cloud = GetCloud(container);
			QVERIFY(cloud);
			QCOMPARE(cloud->size(), pointCount);
			for (unsigned i = 0; i < pointCount; ++i)
			{
				const CCVector3* P = cloud->getPoint(i);
				const CCVector3  Q = expected(i);
				if (P->x != Q.x || P->y != Q.y || P->z != Q.z)
				{
					QFAIL(qPrintable(QString("Point #%1 is (%2) instead of (%3)").arg(i).arg(ToString(*P), ToString(Q))));
				}
			}
		}
	}
};

QTEST_MAIN(TestAsciiFilter)
#include "TestAsciiFilter.moc"
