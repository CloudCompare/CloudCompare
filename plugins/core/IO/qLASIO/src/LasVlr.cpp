// ##########################################################################
// #                                                                        #
// #                CLOUDCOMPARE PLUGIN: LAS-IO Plugin                      #
// #                                                                        #
// #  This program is free software; you can redistribute it and/or modify  #
// #  it under the terms of the GNU General Public License as published by  #
// #  the Free Software Foundation; version 2 of the License.               #
// #                                                                        #
// #  This program is distributed in the hope that it will be useful,       #
// #  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
// #  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         #
// #  GNU General Public License for more details.                          #
// #                                                                        #
// #                   COPYRIGHT: Thomas Montaigu                           #
// #                                                                        #
// ##########################################################################

#include "../include/LasVlr.h"

// Local
#include "../include/CopcLoader.h"

// qCC_db
#include <ccPointCloud.h>

// Qt
#include <QtGlobal>

// System
#include <algorithm>
#include <cstring>
#include <limits>

namespace
{
	// Extra Scalar Fields are stored in BIN files as fixed-size records. The layout below is the one of the
	// LasExtraScalarField structure in CC 2.14.0 (64 bits), as this version and the previous ones directly dump
	// and load the structure. This way, files can be exchanged with these versions.
	//
	// This is a file format: it must not change, even if the LasExtraScalarField class does.
	namespace EsfRecord
	{
		constexpr int SIZE        = 296;
		constexpr int TYPE        = 0;   // uint32
		constexpr int DIMENSIONS  = 4;   // uint32
		constexpr int OPTIONS     = 8;   // uint8
		constexpr int NAME        = 9;   // 32 chars + NUL
		constexpr int DESCRIPTION = 42;  // 32 chars
		constexpr int NO_DATA     = 74;  // 3 x 8 bytes
		constexpr int MINS        = 98;  // 3 x 8 bytes
		constexpr int MAXS        = 122; // 3 x 8 bytes, then 6 bytes of padding
		constexpr int SCALES      = 152; // 3 x double
		constexpr int OFFSETS     = 176; // 3 x double
		constexpr int BYTE_OFFSET = 200; // uint32, then 4 bytes of padding
		constexpr int POINTERS    = 208; // 3 x std::shared_ptr (always null)
		constexpr int CC_NAME     = 256; // 40 chars

		// Before 2026SEP28 (#2426), the scalar fields were stored as 3 standard pointers
		constexpr int OLD_SIZE    = 272;
		constexpr int OLD_CC_NAME = 232;

		static_assert(CC_NAME + sizeof(LasExtraScalarField::ccName) == SIZE);
		static_assert(OLD_CC_NAME + sizeof(LasExtraScalarField::ccName) == OLD_SIZE);
	} // namespace EsfRecord

	// Between 2.14.0 and 2.14.1, the development version saved this marker instead of the number of fields,
	// followed by the actual number of fields and by records of 186 bytes that don't contain the type of the field
	constexpr quint64 DEV_FORMAT_MARKER      = std::numeric_limits<quint64>::max();
	constexpr int     DEV_FORMAT_RECORD_SIZE = 186;

	void ToRecord(const LasExtraScalarField& field, char* record)
	{
		const uint32_t type       = static_cast<uint32_t>(field.type);
		const uint32_t dimensions = static_cast<uint32_t>(field.dimensions);
		const uint32_t byteOffset = field.byteOffset;

		memset(record, 0, EsfRecord::SIZE);
		memcpy(record + EsfRecord::TYPE, &type, sizeof(type));
		memcpy(record + EsfRecord::DIMENSIONS, &dimensions, sizeof(dimensions));
		memcpy(record + EsfRecord::OPTIONS, &field.options, sizeof(field.options));
		memcpy(record + EsfRecord::NAME, field.name, LasExtraScalarField::MAX_NAME_SIZE);
		memcpy(record + EsfRecord::DESCRIPTION, field.description, sizeof(field.description));
		memcpy(record + EsfRecord::NO_DATA, field.noData, sizeof(field.noData));
		memcpy(record + EsfRecord::MINS, field.mins, sizeof(field.mins));
		memcpy(record + EsfRecord::MAXS, field.maxs, sizeof(field.maxs));
		memcpy(record + EsfRecord::SCALES, field.scales, sizeof(field.scales));
		memcpy(record + EsfRecord::OFFSETS, field.offsets, sizeof(field.offsets));
		memcpy(record + EsfRecord::BYTE_OFFSET, &byteOffset, sizeof(byteOffset));
		memcpy(record + EsfRecord::CC_NAME, field.ccName, sizeof(field.ccName));
	}

	/// Returns false if the record is not a valid Extra Scalar Field
	bool FromRecord(const char* record, bool oldRecord, LasExtraScalarField& field)
	{
		uint32_t type       = 0;
		uint32_t dimensions = 0;
		uint32_t byteOffset = 0;
		memcpy(&type, record + EsfRecord::TYPE, sizeof(type));
		memcpy(&dimensions, record + EsfRecord::DIMENSIONS, sizeof(dimensions));
		memcpy(&byteOffset, record + EsfRecord::BYTE_OFFSET, sizeof(byteOffset));

		if (type <= LasExtraScalarField::Undocumented || type >= LasExtraScalarField::Invalid || dimensions < 1 || dimensions > LasExtraScalarField::MAX_DIM_SIZE)
		{
			return false;
		}

		// Before 2026OCT04 (#2444), the name was not followed by a NUL: the members between the name
		// and the padding were stored one byte before
		const int shift = (oldRecord || record[EsfRecord::NAME + LasExtraScalarField::MAX_NAME_SIZE] != 0 ? 1 : 0);

		field.type       = static_cast<LasExtraScalarField::DataType>(type);
		field.dimensions = static_cast<LasExtraScalarField::DimensionSize>(dimensions);
		field.byteOffset = byteOffset;
		memcpy(&field.options, record + EsfRecord::OPTIONS, sizeof(field.options));
		memcpy(field.name, record + EsfRecord::NAME, LasExtraScalarField::MAX_NAME_SIZE);
		memcpy(field.description, record + EsfRecord::DESCRIPTION - shift, sizeof(field.description));
		memcpy(field.noData, record + EsfRecord::NO_DATA - shift, sizeof(field.noData));
		memcpy(field.mins, record + EsfRecord::MINS - shift, sizeof(field.mins));
		memcpy(field.maxs, record + EsfRecord::MAXS - shift, sizeof(field.maxs));
		memcpy(field.scales, record + EsfRecord::SCALES, sizeof(field.scales));
		memcpy(field.offsets, record + EsfRecord::OFFSETS, sizeof(field.offsets));
		memcpy(field.ccName, record + (oldRecord ? EsfRecord::OLD_CC_NAME : EsfRecord::CC_NAME), sizeof(field.ccName));
		field.ccName[sizeof(field.ccName) - 1] = 0;

		return true;
	}

	/// Returns the size of the next Extra Scalar Field record, without reading it (0 if there's no complete record left)
	/** All the records of a given file have the same size.
	 **/
	int NextRecordSize(QDataStream& arch)
	{
		char         buffer[EsfRecord::SIZE];
		const qint64 available = (arch.device() ? arch.device()->peek(buffer, EsfRecord::SIZE) : 0);
		if (available < EsfRecord::SIZE)
		{
			return (available < EsfRecord::OLD_SIZE ? 0 : EsfRecord::OLD_SIZE);
		}

		const auto isNull = [&buffer](int begin, int end)
		{
			return std::all_of(buffer + begin, buffer + end, [](char c)
			                   { return c == 0; });
		};

		if (!isNull(EsfRecord::OLD_CC_NAME, EsfRecord::CC_NAME))
		{
			// null pointers in a recent record: it can only be the 'ccName' of an old one
			return EsfRecord::OLD_SIZE;
		}
		if (buffer[EsfRecord::CC_NAME] != 0)
		{
			// 'ccName' of a recent record (it would have started before in an old one)
			return EsfRecord::SIZE;
		}
		// 'ccName' is empty. The last bytes are either the end of it (null), or what follows an old record:
		// another record (that starts with its type) or another piece of meta-data (that starts with the length of its key)
		return isNull(EsfRecord::OLD_SIZE, EsfRecord::SIZE) ? EsfRecord::SIZE : EsfRecord::OLD_SIZE;
	}
} // namespace

QDataStream& operator<<(QDataStream& arch, const LasVlr& object)
{
	arch << static_cast<quint64>(object.vlrs.size());
	for (const laszip_vlr_struct& v : object.vlrs)
	{
		arch << v.reserved;
		arch.writeRawData(v.user_id, 16 * sizeof(laszip_CHAR));
		arch << v.record_id;
		arch << v.record_length_after_header;
		arch.writeRawData(v.description, 32 * sizeof(laszip_CHAR));
		arch.writeRawData(reinterpret_cast<const char*>(v.data), v.record_length_after_header);
	}

	arch << static_cast<quint64>(object.extraScalarFields.size());
	for (const LasExtraScalarField& e : object.extraScalarFields)
	{
		char record[EsfRecord::SIZE];
		ToRecord(e, record);
		arch.writeRawData(record, EsfRecord::SIZE);
	}
	return arch;
}

QDataStream& operator>>(QDataStream& arch, LasVlr& object)
{
	quint64 vlrSize = 0;
	arch >> vlrSize;
	object.vlrs.reserve(vlrSize);
	for (quint64 i = 0; i < vlrSize; ++i)
	{
		laszip_vlr_struct v;
		arch >> v.reserved;
		arch.readRawData(reinterpret_cast<char*>(v.user_id), 16 * sizeof(laszip_CHAR));
		arch >> v.record_id;
		arch >> v.record_length_after_header;
		arch.readRawData(reinterpret_cast<char*>(v.description), 32 * sizeof(laszip_CHAR));
		{
			v.data = new laszip_U8[v.record_length_after_header]; // released by ~LasVlr
			arch.readRawData(reinterpret_cast<char*>(v.data), v.record_length_after_header);
		}
		object.vlrs.push_back(v);
	}

	quint64 extraScalarFieldCount = 0;
	arch >> extraScalarFieldCount;

	if (extraScalarFieldCount == DEV_FORMAT_MARKER)
	{
		// the type of the fields was not saved: we can only skip them (the scalar fields themselves are not impacted)
		arch >> extraScalarFieldCount;
		for (quint64 i = 0; i < extraScalarFieldCount && arch.status() == QDataStream::Ok; ++i)
		{
			if (arch.skipRawData(DEV_FORMAT_RECORD_SIZE) != DEV_FORMAT_RECORD_SIZE)
			{
				arch.setStatus(QDataStream::ReadPastEnd);
			}
		}
		ccLog::Warning(QString("[LAS] File saved by a development version of CloudCompare: the description of %1 extra field(s) can't be restored. They will be considered as new fields if the cloud is saved as a LAS file.").arg(extraScalarFieldCount));
		return arch;
	}

	if (extraScalarFieldCount == 0)
	{
		return arch;
	}

	const int recordSize = NextRecordSize(arch);
	if (recordSize == 0)
	{
		ccLog::Warning("[LAS] Unexpected end of file while reading the extra fields");
		arch.setStatus(QDataStream::ReadPastEnd);
		return arch;
	}

	object.extraScalarFields.reserve(extraScalarFieldCount);
	for (quint64 i = 0; i < extraScalarFieldCount; ++i)
	{
		char record[EsfRecord::SIZE] = {0};
		if (arch.readRawData(record, recordSize) != recordSize)
		{
			ccLog::Warning("[LAS] Unexpected end of file while reading the extra fields");
			arch.setStatus(QDataStream::ReadPastEnd);
			return arch;
		}

		LasExtraScalarField e;
		if (FromRecord(record, recordSize == EsfRecord::OLD_SIZE, e))
		{
			object.extraScalarFields.push_back(e);
		}
		else
		{
			ccLog::Warning(QString("[LAS] Invalid description for extra field #%1 (ignored)").arg(i + 1));
		}
	}

	return arch;
}

LasVlr::LasVlr(const laszip_header& header)
{
	const auto vlrShouldBeCopied = [](const laszip_vlr_struct& vlr)
	{
		// Currently, we avoid copying back the COPC VLR (due to potential modifications to the file)
		return !LasDetails::IsLaszipVlr(vlr) && !LasDetails::IsExtraBytesVlr(vlr) && !copc::CopcLoader::IsCOPCVlr(vlr);
	};

	ptrdiff_t numVlrs = std::count_if(header.vlrs, header.vlrs + header.number_of_variable_length_records, vlrShouldBeCopied);
	if (numVlrs > 0)
	{
		vlrs.resize(numVlrs);
		laszip_U32 j = 0;
		for (laszip_U32 i = 0; i < header.number_of_variable_length_records; ++i)
		{
			if (vlrShouldBeCopied(header.vlrs[i]))
			{
				LasDetails::CloneVlrInto(header.vlrs[i], vlrs[j]);
				j++;
			}
		}
	}
}

LasVlr& LasVlr::operator=(LasVlr rhs)
{
	LasVlr::Swap(*this, rhs);
	return *this;
}

LasVlr::LasVlr(const LasVlr& rhs)
    : extraScalarFields(rhs.extraScalarFields)
{
	if (rhs.numVlrs() != 0)
	{
		vlrs.resize(rhs.numVlrs());
		for (laszip_U32 i = 0; i < rhs.numVlrs(); ++i)
		{
			LasDetails::CloneVlrInto(rhs.vlrs[i], vlrs[i]);
		}
	}
}

LasVlr::~LasVlr()
{
	// the VLR data buffers belong to this object (allocated by CloneVlrInto or operator>>)
	for (laszip_vlr_struct& vlr : vlrs)
	{
		delete[] vlr.data;
	}
}

void LasVlr::Swap(LasVlr& lhs, LasVlr& rhs) noexcept
{
	std::swap(lhs.vlrs, rhs.vlrs);
	std::swap(lhs.extraScalarFields, rhs.extraScalarFields);
}
