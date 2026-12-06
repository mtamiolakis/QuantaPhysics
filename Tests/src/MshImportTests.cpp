#include <doctest/doctest.h>

#include <Quanta/Utilities/TetrahedralMesh.h>

#include <cmath>

using namespace Quanta::Utilities;

namespace
{
	// A sphere welded onto a box corner, exported from Salome as .msh 4.1: volumes "Bone" (sphere) and "Flesh" (box), surface "Pinned".
	void CheckTestModel(const TetrahedralMesh& mesh, const MshImportReport& report)
	{
		CHECK(mesh.vertices.size() == 146);
		CHECK(mesh.tetrahedra.size() == 373 * 4);

		REQUIRE(mesh.subMeshes.size() == 2);
		CHECK(mesh.FindSubMesh("Bone") == 0);
		CHECK(mesh.FindSubMesh("Flesh") == 1);
		CHECK(mesh.subMeshes[0].tetrahedronCount == 138);
		CHECK(mesh.subMeshes[1].firstTetrahedron == 138);
		CHECK(mesh.subMeshes[1].tetrahedronCount == 235);

		REQUIRE(mesh.vertexSets.size() == 1);
		CHECK(mesh.FindVertexSet("Pinned") == 0);
		CHECK(mesh.vertexSets[0].dimension == 2);
		CHECK(mesh.vertexSets[0].vertices.size() == 26);
		for (const uint32_t v : mesh.vertexSets[0].vertices)
			CHECK(std::abs(mesh.vertices[v].z - 200.0f) < 1e-3f);   // Pinned is the box face at z = 200

		CHECK(report.skippedElements == 0);
		CHECK(report.skippedSections == 0);
	}
}

TEST_SUITE("Msh import")
{
	TEST_CASE("An ASCII .msh 4.1 file imports its submeshes and vertex sets")
	{
		TetrahedralMesh mesh;
		MshImportReport report;
		REQUIRE_MESSAGE(ImportTetrahedralMeshFromMshFile(QUANTA_TEST_RESOURCES "ImportAscii.msh", {}, mesh, &report), report.error);
		CheckTestModel(mesh, report);
	}

	TEST_CASE("A binary .msh 4.1 file imports the same as its ASCII export")
	{
		TetrahedralMesh ascii, binary;
		MshImportReport asciiReport, binaryReport;
		REQUIRE_MESSAGE(ImportTetrahedralMeshFromMshFile(QUANTA_TEST_RESOURCES "ImportAscii.msh", {}, ascii, &asciiReport), asciiReport.error);
		REQUIRE_MESSAGE(ImportTetrahedralMeshFromMshFile(QUANTA_TEST_RESOURCES "ImportBinary.msh", {}, binary, &binaryReport), binaryReport.error);

		CheckTestModel(binary, binaryReport);
		CHECK(ascii.tetrahedra == binary.tetrahedra);

		// ASCII coordinates are rounded text, so allow a last-bit difference from the binary doubles.
		REQUIRE(ascii.vertices.size() == binary.vertices.size());
		for (size_t i = 0; i < ascii.vertices.size(); i++)
		{
			CAPTURE(i);
			CHECK(std::abs(ascii.vertices[i].x - binary.vertices[i].x) <= 1e-3f);
			CHECK(std::abs(ascii.vertices[i].y - binary.vertices[i].y) <= 1e-3f);
			CHECK(std::abs(ascii.vertices[i].z - binary.vertices[i].z) <= 1e-3f);
		}

		CHECK(ascii.vertexSets[0].vertices == binary.vertexSets[0].vertices);
	}

	TEST_CASE("Up axis Z turns the file's +Z into +Y")
	{
		MshImportOptions options;
		options.upAxis = UpAxis::Z;

		TetrahedralMesh mesh;
		MshImportReport report;
		REQUIRE_MESSAGE(ImportTetrahedralMeshFromMshFile(QUANTA_TEST_RESOURCES "ImportAscii.msh", options, mesh, &report), report.error);

		for (const uint32_t v : mesh.vertexSets[0].vertices)
			CHECK(std::abs(mesh.vertices[v].y - 200.0f) < 1e-3f);   // The z = 200 face is now at y = 200
	}
}