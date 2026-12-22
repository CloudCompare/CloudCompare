// qLASIO
#include <LasExtraScalarField.h>
#include <LasVlr.h>

// Qt
#include <QBuffer>
#include <QDataStream>
#include <QObject>
#include <QTest>

// System
#include <cstring>
#include <limits>

namespace
{
	// The LasExtraScalarField structure as it was dumped in BIN files by the different versions of CC.
	// They are declared here (and not deduced from the reader) so that the test is independent.
	// NameSize was 32 before 2026OCT04 (#2444), and PointerCount was 3 before 2026SEP28 (#2426).
	template <int NameSize, int PointerCount>
	struct Dump
	{
		int32_t  type;
		int32_t  dimensions;
		uint8_t  options;
		char     name[NameSize];
		char     description[32];
		uint8_t  noData[3][8];
		uint8_t  mins[3][8];
		uint8_t  maxs[3][8];
		double   scales[3];
		double   offsets[3];
		uint32_t byteOffset;
		uint64_t scalarFields[PointerCount];
		char     ccName[40];
	};
	using DumpBefore2426 = Dump<32, 3>;
	using DumpBefore2444 = Dump<32, 6>;
	using Dump2140       = Dump<33, 6>;
	static_assert(sizeof(DumpBefore2426) == 272);
	static_assert(sizeof(DumpBefore2444) == 296);
	static_assert(sizeof(Dump2140) == 296);

	// what follows the VLRs in a BIN file: the key of the next piece of meta-data
	const QString NextKey("LAS.version.major");

	std::vector<LasExtraScalarField> Fields(int count, const char* ccName)
	{
		std::vector<LasExtraScalarField> fields;
		for (int i = 0; i < count; ++i)
		{
			LasExtraScalarField field;
			field.type       = (i % 2 ? LasExtraScalarField::f32 : LasExtraScalarField::i32);
			field.dimensions = (i == 2 ? LasExtraScalarField::DimensionSize::Three : LasExtraScalarField::DimensionSize::One);
			field.options    = 30;
			strcpy(field.name, qPrintable(QString("field_%1").arg(i)));
			strcpy(field.description, qPrintable(QString("description %1").arg(i)));
			strcpy(field.ccName, ccName);
			for (int d = 0; d < 3; ++d)
			{
				std::memset(field.noData[d], 0x10 + d, 8);
				std::memset(field.mins[d], 0x20 + d, 8);
				std::memset(field.maxs[d], 0x30 + d, 8);
				field.scales[d]  = 0.01 * (d + 1);
				field.offsets[d] = 100.0 + d;
			}
			field.byteOffset = 4 * i;
			fields.push_back(field);
		}
		return fields;
	}

	template <class D>
	QByteArray DumpFields(const std::vector<LasExtraScalarField>& fields)
	{
		QByteArray  bytes;
		QDataStream stream(&bytes, QIODevice::WriteOnly);
		stream << quint64(0) << static_cast<quint64>(fields.size());
		for (const LasExtraScalarField& field : fields)
		{
			D dump;
			std::memset(&dump, 0, sizeof(D));
			dump.type       = static_cast<int32_t>(field.type);
			dump.dimensions = static_cast<int32_t>(field.dimensions);
			dump.options    = field.options;
			std::memcpy(dump.name, field.name, 32);
			std::memcpy(dump.description, field.description, sizeof(dump.description));
			std::memcpy(dump.noData, field.noData, sizeof(dump.noData));
			std::memcpy(dump.mins, field.mins, sizeof(dump.mins));
			std::memcpy(dump.maxs, field.maxs, sizeof(dump.maxs));
			std::memcpy(dump.scales, field.scales, sizeof(dump.scales));
			std::memcpy(dump.offsets, field.offsets, sizeof(dump.offsets));
			dump.byteOffset = field.byteOffset;
			std::memcpy(dump.ccName, field.ccName, sizeof(dump.ccName));
			stream.writeRawData(reinterpret_cast<const char*>(&dump), sizeof(D));
		}
		return bytes;
	}

	void Compare(const std::vector<LasExtraScalarField>& fields, const std::vector<LasExtraScalarField>& expected)
	{
		QCOMPARE(fields.size(), expected.size());
		for (size_t i = 0; i < fields.size(); ++i)
		{
			const LasExtraScalarField& f = fields[i];
			const LasExtraScalarField& e = expected[i];
			QCOMPARE(f.type, e.type);
			QCOMPARE(static_cast<int>(f.dimensions), static_cast<int>(e.dimensions));
			QCOMPARE(f.options, e.options);
			QCOMPARE(QString(f.name), QString(e.name));
			QCOMPARE(QString(f.description), QString(e.description));
			QCOMPARE(QString(f.ccName), QString(e.ccName));
			QCOMPARE(f.byteOffset, e.byteOffset);
			QVERIFY(std::memcmp(f.noData, e.noData, sizeof(f.noData)) == 0);
			QVERIFY(std::memcmp(f.mins, e.mins, sizeof(f.mins)) == 0);
			QVERIFY(std::memcmp(f.maxs, e.maxs, sizeof(f.maxs)) == 0);
			for (int d = 0; d < 3; ++d)
			{
				QCOMPARE(f.scales[d], e.scales[d]);
				QCOMPARE(f.offsets[d], e.offsets[d]);
				QVERIFY(f.scalarFields[d] == nullptr);
			}
		}
	}

	// Reads the VLRs, and checks that the stream is then exactly at the start of the next piece of meta-data
	void Read(QByteArray bytes, LasVlr& vlr)
	{
		{
			QDataStream stream(&bytes, QIODevice::Append);
			stream << NextKey << QVariant(1) << QString("LAS.version.minor") << QVariant(4);
		}
		QDataStream stream(bytes);
		QString     key;
		stream >> vlr >> key;
		QCOMPARE(stream.status(), QDataStream::Ok);
		QCOMPARE(key, NextKey);
	}
} // namespace

// Reads and writes the Extra Scalar Fields stored in the meta-data of a cloud (BIN files)
class TestLasVlrMetadata : public QObject
{
	Q_OBJECT

  private slots:

	void read_data()
	{
		QTest::addColumn<int>("version");
		QTest::addColumn<int>("fieldCount");
		QTest::addColumn<QString>("ccName");

		const char* versions[]{"before #2426", "before #2444", "2.14.0"};
		// no name, a name that ends before / after the point where the records of both sizes overlap
		const char* ccNames[]{"", "Intensity (Extra)", "a_much_longer_field_name (Extra)"};
		for (int version = 0; version < 3; ++version)
		{
			for (int fieldCount : {1, 2, 3})
			{
				for (const char* ccName : ccNames)
				{
					QTest::addRow("%s, %d field(s), ccName '%s'", versions[version], fieldCount, ccName) << version << fieldCount << QString(ccName);
				}
			}
		}
	}

	void read()
	{
		QFETCH(int, version);
		QFETCH(int, fieldCount);
		QFETCH(QString, ccName);

		const std::vector<LasExtraScalarField> fields = Fields(fieldCount, qPrintable(ccName));

		LasVlr vlr;
		Read(version == 0 ? DumpFields<DumpBefore2426>(fields) : version == 1 ? DumpFields<DumpBefore2444>(fields)
		                                                                      : DumpFields<Dump2140>(fields),
		     vlr);
		Compare(vlr.extraScalarFields, fields);
	}

	void write()
	{
		// the files have to be readable by 2.14.0, that directly loads the structure
		LasVlr vlr;
		vlr.extraScalarFields = Fields(3, "Intensity (Extra)");

		QByteArray  bytes;
		QDataStream stream(&bytes, QIODevice::WriteOnly);
		stream << vlr;
		QCOMPARE(bytes, DumpFields<Dump2140>(vlr.extraScalarFields));
	}

	void developmentFormat()
	{
		// format used between 2.14.0 and 2.14.1: the fields have no type, they must be skipped
		QByteArray bytes;
		{
			QDataStream stream(&bytes, QIODevice::WriteOnly);
			stream << quint64(0) << std::numeric_limits<quint64>::max() << quint64(2);
			const QByteArray record = QByteArray(1, 1) + QByteArray(185, 'x');
			stream.writeRawData(record.constData(), static_cast<int>(record.size()));
			stream.writeRawData(record.constData(), static_cast<int>(record.size()));
		}
		LasVlr vlr;
		Read(bytes, vlr);
		QVERIFY(vlr.extraScalarFields.empty());
	}

	void invalidRecord()
	{
		std::vector<LasExtraScalarField> fields = Fields(2, "");
		fields[0].type                          = LasExtraScalarField::Invalid;

		LasVlr vlr;
		Read(DumpFields<Dump2140>(fields), vlr);
		Compare(vlr.extraScalarFields, {fields[1]});
	}

	void truncated()
	{
		QByteArray  bytes = DumpFields<Dump2140>(Fields(2, "")).chopped(100);
		QDataStream stream(bytes);
		LasVlr      vlr;
		stream >> vlr;
		QCOMPARE(stream.status(), QDataStream::ReadPastEnd);
	}
};

QTEST_GUILESS_MAIN(TestLasVlrMetadata)
#include "TestLasVlrMetadata.moc"
