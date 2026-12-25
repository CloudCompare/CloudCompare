#include "../include/LasExtraScalarField.h"

// Local
#include "../include/LasDetails.h"

// qCC_db
#include <ccLog.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// LASzip
#include <laszip/laszip_api.h>

// Qt
#include <QDataStream>
#include <QFile>

// System
#include <algorithm>
#include <cstring>

void LasExtraScalarField::fromDataStream(QDataStream& dataStream)
{
	dataStream.setByteOrder(QDataStream::ByteOrder::LittleEndian);

	uint8_t dataType = 0;
	dataStream.skipRawData(2);
	dataStream >> dataType >> options;
	dataStream.readRawData(name, 32);
	dataStream.skipRawData(4);
	dataStream.readRawData(reinterpret_cast<char*>(noData), 3 * 8);
	dataStream.readRawData(reinterpret_cast<char*>(mins), 3 * 8);
	dataStream.readRawData(reinterpret_cast<char*>(maxs), 3 * 8);
	dataStream >> scales[0] >> scales[1] >> scales[2];
	dataStream >> offsets[0] >> offsets[1] >> offsets[2];
	dataStream.readRawData(reinterpret_cast<char*>(description), 32);

	auto type_and_dim_size = LasExtraScalarField::DataTypeFromValue(dataType);
	type                   = std::get<0>(type_and_dim_size);
	dimensions             = std::get<1>(type_and_dim_size);
}

void LasExtraScalarField::toDataStream(QDataStream& dataStream) const
{
	dataStream.setByteOrder(QDataStream::ByteOrder::LittleEndian);

	uint8_t emptyByte{0};
	dataStream << emptyByte << emptyByte;
	dataStream << typeCode() << options;
	dataStream.writeRawData(name, 32);
	dataStream << emptyByte << emptyByte << emptyByte << emptyByte;
	dataStream.writeRawData(reinterpret_cast<const char*>(noData), 3 * 8);
	dataStream.writeRawData(reinterpret_cast<const char*>(mins), 3 * 8);
	dataStream.writeRawData(reinterpret_cast<const char*>(maxs), 3 * 8);
	dataStream << scales[0] << scales[1] << scales[2];
	dataStream << offsets[0] << offsets[1] << offsets[2];
	dataStream.writeRawData(reinterpret_cast<const char*>(description), 32);
}

QDataStream& operator>>(QDataStream& dataStream, LasExtraScalarField& extraScalarField)
{
	uint8_t version = 0;
	dataStream.readRawData(reinterpret_cast<char*>(&version), 1);
	if (version != 1)
	{
		ccLog::Warning(QString("[LAS] Unexpected Extra Scalar Field version: %1").arg(version));
		assert(false);
		return dataStream;
	}
	dataStream.readRawData(reinterpret_cast<char*>(&extraScalarField.options), 1);
	dataStream.readRawData(extraScalarField.name, 32);
	dataStream.readRawData(reinterpret_cast<char*>(extraScalarField.noData), 3 * 8);
	dataStream.readRawData(reinterpret_cast<char*>(extraScalarField.mins), 3 * 8);
	dataStream.readRawData(reinterpret_cast<char*>(extraScalarField.maxs), 3 * 8);
	dataStream >> extraScalarField.scales[0] >> extraScalarField.scales[1] >> extraScalarField.scales[2];
	dataStream >> extraScalarField.offsets[0] >> extraScalarField.offsets[1] >> extraScalarField.offsets[2];
	dataStream.readRawData(reinterpret_cast<char*>(extraScalarField.description), 32);

	auto typeAndDimSize         = LasExtraScalarField::DataTypeFromValue(extraScalarField.options);
	extraScalarField.type       = std::get<0>(typeAndDimSize);
	extraScalarField.dimensions = std::get<1>(typeAndDimSize);

	// we don't need to load the scalar fields nor the byte offset here

	return dataStream;
}

QDataStream& operator<<(QDataStream& dataStream, const LasExtraScalarField& extraScalarField)
{
	uint8_t version = 1;
	dataStream.writeRawData(reinterpret_cast<const char*>(&version), 1);
	dataStream.writeRawData(reinterpret_cast<const char*>(&extraScalarField.options), 1);
	dataStream.writeRawData(extraScalarField.name, 32);
	dataStream.writeRawData(reinterpret_cast<const char*>(extraScalarField.noData), 3 * 8);
	dataStream.writeRawData(reinterpret_cast<const char*>(extraScalarField.mins), 3 * 8);
	dataStream.writeRawData(reinterpret_cast<const char*>(extraScalarField.maxs), 3 * 8);
	dataStream << extraScalarField.scales[0] << extraScalarField.scales[1] << extraScalarField.scales[2];
	dataStream << extraScalarField.offsets[0] << extraScalarField.offsets[1] << extraScalarField.offsets[2];
	dataStream.writeRawData(reinterpret_cast<const char*>(extraScalarField.description), 32);

	// we don't need to save the scalar fields nor the byte offset here

	return dataStream;
}

std::tuple<LasExtraScalarField::DataType, LasExtraScalarField::DimensionSize>
LasExtraScalarField::DataTypeFromValue(uint8_t value)
{
	if (value >= 31)
	{
		return {DataType::Invalid, DimensionSize::One};
	}

	if (value == 0)
	{
		return {DataType::Undocumented, DimensionSize::One};
	}

	DimensionSize dimSize = DimensionSize::One;

	// value is now in range [1..30]

	if (value >= 21)
	{
		value -= 20;
		dimSize = DimensionSize::Three;
	}

	if (value >= 11)
	{
		value -= 10;
		dimSize = DimensionSize::Two;
	}

	// value is now be in range [1..10]
	DataType dataType;
	switch (value)
	{
	case 1:
		dataType = DataType::u8;
		break;
	case 3:
		dataType = DataType::u16;
		break;
	case 5:
		dataType = DataType::u32;
		break;
	case 7:
		dataType = DataType::u64;
		break;
	case 2:
		dataType = DataType::i8;
		break;
	case 4:
		dataType = DataType::i16;
		break;
	case 6:
		dataType = DataType::i32;
		break;
	case 8:
		dataType = DataType::i64;
		break;
	case 9:
		dataType = DataType::f32;
		break;
	case 10:
		dataType = DataType::f64;
		break;
	}

	return {dataType, dimSize};
}

unsigned LasExtraScalarField::elementSize() const
{
	switch (type)
	{
	case Undocumented:
	case u8:
		return sizeof(uint8_t);
	case u16:
		return sizeof(uint16_t);
	case u32:
		return sizeof(uint32_t);
	case u64:
		return sizeof(uint64_t);
	case i8:
		return sizeof(int8_t);
	case i16:
		return sizeof(int16_t);
	case i32:
		return sizeof(int32_t);
	case i64:
		return sizeof(int64_t);
	case f32:
		return sizeof(float);
	case f64:
		return sizeof(double);
	case Invalid:
		return 0;
	}

	Q_ASSERT_X(false, "elementSize", "Unhandled data type");
	return 0;
}

unsigned LasExtraScalarField::byteSize() const
{
	return elementSize() * numElements();
}

unsigned LasExtraScalarField::numElements() const
{
	return static_cast<unsigned>(dimensions);
}

std::vector<LasExtraScalarField>
LasExtraScalarField::ParseExtraScalarFields(const laszip_header& laszipHeader, const QString& fileName)
{
	std::vector<LasExtraScalarField> info;

	auto*      extraBytesVlr    = std::find_if(laszipHeader.vlrs,
                                       laszipHeader.vlrs + laszipHeader.number_of_variable_length_records,
                                       LasDetails::IsExtraBytesVlr);
	const bool hasExtraBytesVlr = (extraBytesVlr < laszipHeader.vlrs + laszipHeader.number_of_variable_length_records);
	if (hasExtraBytesVlr)
	{
		info = LasExtraScalarField::ParseExtraScalarFields(*extraBytesVlr);
	}

	if (laszipHeader.version_minor < 4 || laszipHeader.number_of_extended_variable_length_records == 0)
	{
		return info;
	}

	// LASzip does not read the EVLRs, so we look for an "Extra Bytes" EVLR in the file itself
	QFile file(fileName);
	if (!file.open(QFile::ReadOnly))
	{
		ccLog::Warning(QString("[LAS] Failed to re open the las file to read its EVLRs: %1").arg(file.errorString()));
		return info;
	}

	const quint64 fileSize = static_cast<quint64>(file.size());
	quint64       position = laszipHeader.start_of_first_extended_variable_length_record;
	QDataStream   stream(&file);
	for (laszip_U32 i = 0; i < laszipHeader.number_of_extended_variable_length_records; ++i)
	{
		if (position > fileSize || fileSize - position < LasDetails::EvlrHeader::SIZE || !file.seek(static_cast<qint64>(position)))
		{
			ccLog::Warning("[LAS] Invalid EVLR position, the remaining EVLRs are ignored");
			break;
		}

		LasDetails::EvlrHeader evlrHeader;
		stream >> evlrHeader;
		if (stream.status() != QDataStream::Status::Ok)
		{
			ccLog::Warning("[LAS] Failed to read an EVLR header, the remaining EVLRs are ignored");
			break;
		}
		position += LasDetails::EvlrHeader::SIZE;

		if (evlrHeader.recordLength > fileSize - position)
		{
			ccLog::Warning(QString("[LAS] Truncated EVLR (%1 bytes declared, %2 left in the file), the remaining EVLRs are ignored").arg(evlrHeader.recordLength).arg(fileSize - position));
			break;
		}

		if (evlrHeader.isExtraBytes())
		{
			// a point record is at most 65535 bytes long, and each extra field takes at least 1 byte
			constexpr quint64 maxRecordLength = 65535 * VLR_FIELD_SIZE_BYTES;
			if (hasExtraBytesVlr)
			{
				ccLog::Warning("[LAS] The file has both an Extra Bytes VLR and an Extra Bytes EVLR: the Extra Bytes EVLR is ignored");
			}
			else if (evlrHeader.recordLength > maxRecordLength)
			{
				ccLog::Warning(QString("[LAS] The Extra Bytes EVLR is too large (%1 bytes) and is ignored").arg(evlrHeader.recordLength));
			}
			else
			{
				if (evlrHeader.recordLength % VLR_FIELD_SIZE_BYTES != 0)
				{
					ccLog::Warning("[LAS] The Extra Bytes EVLR length is not a multiple of 192 bytes, the last bytes are ignored");
				}
				const QByteArray data = file.read(static_cast<qint64>(evlrHeader.recordLength));
				info                  = LasExtraScalarField::ParseExtraScalarFields(data.constData(), static_cast<size_t>(data.size()));
			}
			break;
		}

		position += evlrHeader.recordLength;
	}

	return info;
}

std::vector<LasExtraScalarField>
LasExtraScalarField::ParseExtraScalarFields(const laszip_vlr_struct& extraBytesVlr)
{
	if (!LasDetails::IsExtraBytesVlr(extraBytesVlr))
	{
		return {};
	}

	return LasExtraScalarField::ParseExtraScalarFields(reinterpret_cast<const char*>(extraBytesVlr.data), extraBytesVlr.record_length_after_header);
}

std::vector<LasExtraScalarField>
LasExtraScalarField::ParseExtraScalarFields(const char* data, size_t size)
{
	std::vector<LasExtraScalarField> info;
	QByteArray                       byteArray(data, static_cast<qsizetype>(size));
	QDataStream                      dataStream(byteArray);

	size_t numExtraFields = size / VLR_FIELD_SIZE_BYTES;

	unsigned byteOffset{0};
	for (size_t j = 0; j < numExtraFields; ++j)
	{
		LasExtraScalarField ebInfo;
		ebInfo.fromDataStream(dataStream);
		ebInfo.byteOffset = byteOffset;

		if (ebInfo.type != DataType::Undocumented && ebInfo.type != LasExtraScalarField::DataType::Invalid)
		{
			info.push_back(ebInfo);
		}
		else
		{
			ccLog::Warning("Undocumented or invalid Extra Bytes are not supported");
		}

		byteOffset += ebInfo.byteSize();
		ccLog::Printf("[LAS] Extra Bytes: Name: '%s', Type: %s -> Size %d, Offset %d",
		              ebInfo.name,
		              ebInfo.typeName().c_str(),
		              ebInfo.byteSize(),
		              ebInfo.byteOffset);
	}
	return info;
}

bool LasExtraScalarField::noDataIsRelevant() const
{
	return options & 1;
}

bool LasExtraScalarField::minIsRelevant() const
{
	return options & 2;
}

bool LasExtraScalarField::maxIsRelevant() const
{
	return options & 4;
}

bool LasExtraScalarField::scaleIsRelevant() const
{
	return options & 8;
}

bool LasExtraScalarField::offsetIsRelevant() const
{
	return options & 16;
}

void LasExtraScalarField::setScaleIsRelevant(bool isRelevant)
{
	if (isRelevant)
	{
		options |= 8;
	}
	else
	{
		options &= ~8;
	}
}

void LasExtraScalarField::setOffsetIsRelevant(bool isRelevant)
{
	if (isRelevant)
	{
		options |= 16;
	}
	else
	{
		options &= ~16;
	}
}

LasExtraScalarField::Kind LasExtraScalarField::kind() const
{
	switch (type)
	{
	case LasExtraScalarField::Undocumented:
	case LasExtraScalarField::Invalid:
	case LasExtraScalarField::u8:
	case LasExtraScalarField::u16:
	case LasExtraScalarField::u32:
	case LasExtraScalarField::u64:
		return Unsigned;
	case LasExtraScalarField::i8:
	case LasExtraScalarField::i16:
	case LasExtraScalarField::i32:
	case LasExtraScalarField::i64:
		return Signed;
	case LasExtraScalarField::f32:
	case LasExtraScalarField::f64:
		return Floating;
	}
	return Unsigned;
}

void LasExtraScalarField::InitExtraBytesVlr(laszip_vlr_struct& vlr, const std::vector<LasExtraScalarField>& extraFields)
{
	strcpy(vlr.user_id, "LASF_Spec");
	vlr.record_id = 4;

	// the length of a VLR payload is stored on 16 bits, so the descriptor cannot
	// describe more fields than that. The caller is expected to have checked this
	// already, we only make sure we never write past the end of the buffer.
	const size_t fieldCount = std::min(extraFields.size(), MAX_EXTRA_FIELDS_IN_VLR);
	if (fieldCount != extraFields.size())
	{
		ccLog::Warning(QString("[LAS] Only the first %1 extra scalar fields can be described (out of %2)").arg(fieldCount).arg(extraFields.size()));
	}
	vlr.record_length_after_header = static_cast<laszip_U16>(VLR_FIELD_SIZE_BYTES * fieldCount);
	std::fill(vlr.description, vlr.description + 32, 0);
	vlr.data = new laszip_U8[vlr.record_length_after_header];

	QByteArray byteArray;
	byteArray.resize(vlr.record_length_after_header);
	QDataStream dataStream(&byteArray, QIODevice::WriteOnly);
	for (size_t i = 0; i < fieldCount; ++i)
	{
		extraFields[i].toDataStream(dataStream);
	}
	Q_ASSERT(byteArray.size() == vlr.record_length_after_header);
	std::copy(byteArray.begin(), byteArray.end(), vlr.data);
}

uint8_t LasExtraScalarField::typeCode() const
{
	Q_ASSERT(type != DataType::Invalid);
	uint8_t code = static_cast<uint8_t>(type);
	code += (10 * (numElements() - 1));
	return code;
}

std::string LasExtraScalarField::typeName() const
{
	switch (type)
	{
	case Undocumented:
		return "Undocumented";
	case u8:
		return "u8";
	case u16:
		return "u16";
	case u32:
		return "u32";
	case u64:
		return "u64";
	case i8:
		return "i8";
	case i16:
		return "i16";
	case i32:
		return "i32";
	case i64:
		return "i64";
	case f32:
		return "f32";
	case f64:
		return "f64";
	case Invalid:
		return "Invalid";
	}
	return "";
}

unsigned LasExtraScalarField::TotalExtraBytesSize(const std::vector<LasExtraScalarField>& extraScalarFields)
{
	return std::accumulate(extraScalarFields.begin(),
	                       extraScalarFields.end(),
	                       0,
	                       [](unsigned sum, const LasExtraScalarField& field)
	                       { return sum + field.byteSize(); });
}

void LasExtraScalarField::resetScalarFieldsPointers()
{
	for (unsigned i = 0; i < MAX_DIM_SIZE; ++i)
	{
		scalarFields[i] = nullptr;
	}
}

void LasExtraScalarField::UpdateByteOffsets(std::vector<LasExtraScalarField>& extraFields)
{
	unsigned byteOffset{0};
	for (LasExtraScalarField& extraScalarField : extraFields)
	{
		extraScalarField.byteOffset = byteOffset;
		byteOffset += extraScalarField.byteSize();
	}
}

void LasExtraScalarField::MatchExtraBytesToScalarFields(std::vector<LasExtraScalarField>& extraScalarFields, const ccPointCloud& pointCloud)
{
	for (LasExtraScalarField& extraScalarField : extraScalarFields)
	{
		if (extraScalarField.numElements() > 1)
		{
			if (extraScalarField.numElements() > MAX_DIM_SIZE)
			{
				assert(false);
				continue;
			}

			// Array fields are split into multiple ccScalarField
			// and each of them has the index appended to the name
			char     name[50];
			unsigned found{0};
			for (unsigned i = 0; i < extraScalarField.numElements(); ++i)
			{
				snprintf(name, 50, "%s [%d]", extraScalarField.name, i);
				int pos = pointCloud.getScalarFieldIndexByName(name);
				if (pos >= 0)
				{
					extraScalarField.scalarFields[i] = pointCloud.getCCScalarField(pos);
					found++;
					ccLog::Warningf("[LAS] field '%s' found", name);
				}
				else
				{
					ccLog::Warningf("[LAS] field '%s' not found", name);
					extraScalarField.scalarFields[i] = nullptr;
				}
			}
		}
		else
		{
			const char* nameToSearch = nullptr;
			if (extraScalarField.ccName[0] != 0)
			{
				// This field's name clashed with existing ccScalarField when created
				nameToSearch = extraScalarField.ccName;
			}
			else
			{
				nameToSearch = extraScalarField.name;
			}
			int pos = pointCloud.getScalarFieldIndexByName(nameToSearch);
			if (pos >= 0)
			{
				extraScalarField.scalarFields[0] = pointCloud.getCCScalarField(pos);
			}
			else
			{
				ccLog::Warningf("[LAS] field '%s' not found", nameToSearch);
			}
		}
	}
	// Remove any Extra Scalar Field for which we could not get _all_ the corresponding
	// ccScalarField
	const auto notAllScalarFieldWereFound = [](const LasExtraScalarField& extraScalarField)
	{
		const auto ptrIsNull = [](const ccScalarField::Shared& ptr)
		{
			return ptr == nullptr;
		};
		return std::any_of(extraScalarField.scalarFields,
		                   extraScalarField.scalarFields + extraScalarField.numElements(),
		                   ptrIsNull);
	};

	auto firstToRemove = std::remove_if(extraScalarFields.begin(), extraScalarFields.end(), notAllScalarFieldWereFound);

	extraScalarFields.erase(firstToRemove, extraScalarFields.end());
}
